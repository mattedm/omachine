// SPDX-FileCopyrightText: 2026 MattEdm
// SPDX-License-Identifier: GPL-3.0-or-later
// Pong between two manipulators: see pong.h

#include "pong.h"
#include "motor_task.h"

#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_now.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_wifi.h"

static const char *TAG = "pong";

#define PONG_MAGIC   0x50   // first byte of a Pong frame (never OM_PROTOCOL_VERSION or OM_UPDATE_MAGIC)
#define PONG_VERSION 2      // 2: round field (paddles and ball sent as below)

// Flip if moving the handle moves the paddle the wrong way round the rim
#define PONG_HANDLE_REVERSED 0

#define PONG_SEND_US             10000     // each handle sends 100 frames a second
#define PONG_OPPONENT_TIMEOUT_US 1000000   // nothing from the other player for this long: gone
// Replies to the controller stay off this long after the game, so it sees the link drop
// (its LINK_TIMEOUT_MS is 500) and starts its counters afresh on reconnecting
#define PONG_LINK_HOLD_US        1000000
#define PONG_SERVE_US            1000000   // ball held in the middle before a serve
#define PONG_POINT_US            1000000   // pause after a miss
#define PONG_OVER_US             4000000   // the result stays up this long, then a new game
#define PONG_BUZZ_HIT_US         60000
#define PONG_BUZZ_MISS_US        300000

// Ball speed in field radii per second, sped up on every hit
#define BALL_SPEED_START 0.9f
#define BALL_SPEED_UP    1.06f
#define BALL_SPEED_MAX   2.6f
#define BALL_SERVE_DEG   35.0f   // a serve leaves up to this far either side of straight at a player
// Off a paddle the ball bounces like off a mirror, turned up to this much more the further from
// the paddle's centre it hit...
#define BALL_ENGLISH_DEG 30.0f
// ...and always leaves at least this steeply across the middle, so it can't skim round the rim
#define BALL_MIN_DEG     20.0f
#define BALL_OUT_R       1.2f    // a missed ball is gone (the point scored) once this far out

#define DEG (float)(M_PI / 180.0)
#define TWO_PI (float)(2.0 * M_PI)
#define PADDLE_HALF (PONG_PADDLE_HALF_DEG * DEG)
#define BALL_R ((float)PONG_BALL_PX * 0.5f / PONG_FIELD_R_PX)

typedef struct __attribute__((packed)) {
  uint8_t  magic;       // PONG_MAGIC
  uint8_t  version;     // PONG_VERSION
  uint8_t  seq;
  uint8_t  phase;       // PongPhase (host's)
  uint16_t paddle;      // the sender's paddle centre, world angle 0..2 pi as 0..65535
  uint16_t ball_x;      // host's ball, world -1..1 as 0..65535
  uint16_t ball_y;
  uint8_t  score[2];    // host, guest
  uint8_t  hits[2];     // running count of hits on each paddle (wraps): the buzz
  uint8_t  misses[2];   // running count of balls past each paddle (wraps): the long buzz
  uint8_t  reserved[2];
} pong_frame_t;
// Not the size of either link frame (13 and 46 bytes), so neither board mistakes one for those
static_assert(sizeof(pong_frame_t) == 18, "pong frame layout");

static const uint8_t BROADCAST_MAC[ESP_NOW_ETH_ALEN] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

volatile bool pongActive = false;
volatile int64_t pongBuzzUntilUs = 0;

static volatile int64_t s_endedUs = INT64_MIN / 2;
static volatile bool s_peerAdded = false;

// Shared by the link task (pongTick), the Wi-Fi task (pongOnRecv) and the display (pongView)
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static uint8_t s_myMac[ESP_NOW_ETH_ALEN];
static bool s_haveOpponent = false;
static uint8_t s_oppMac[ESP_NOW_ETH_ALEN];
static int64_t s_oppHeardUs = 0;
static pong_frame_t s_oppFrame = {};   // the other player's latest
static bool s_host = true;             // true until an opponent with a lower MAC turns up
static float s_myPaddleWorld = 1.5f * (float)M_PI;
// The game, run by the host
static PongPhase s_phase = PONG_WAITING;
static int64_t s_phaseUs = 0;
static float s_bx = 0.0f, s_by = 0.0f, s_vx = 0.0f, s_vy = 0.0f, s_speed = BALL_SPEED_START;
static bool s_flyingOut = false;   // missed: on its way off the field
static int s_outSide = 0;          // whose miss it was
static uint8_t s_score[2], s_hits[2], s_misses[2];
static int s_serveTo = 0;   // 0 the host, 1 the guest
// This handle's own hit and miss counts last seen, for its buzz
static bool s_seenValid = false;
static uint8_t s_seenHits = 0, s_seenMisses = 0;

static float clamp01(float v) { return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v); }
static float wrapAngle(float a)   // into 0..2 pi
{
  a = fmodf(a, TWO_PI);
  return a < 0.0f ? a + TWO_PI : a;
}
static float angleDiff(float a, float b)   // a - b, into -pi..pi
{
  float d = wrapAngle(a - b);
  return d > (float)M_PI ? d - TWO_PI : d;
}
static uint16_t angleToU16(float a) { return (uint16_t)lroundf(wrapAngle(a) / TWO_PI * 65535.0f); }
static float angleFromU16(uint16_t v) { return v / 65535.0f * TWO_PI; }
static uint16_t posToU16(float v) { return (uint16_t)lroundf(clamp01((v + 1.0f) * 0.5f) * 65535.0f); }
static float posFromU16(uint16_t v) { return v / 65535.0f * 2.0f - 1.0f; }

// Where this handle puts its own paddle, as an angle in its own view: round the bottom half, from
// the left (pi) to the right (2 pi), the paddle's ends just reaching the middle line
static float ownPaddle()
{
  float span = endlimit - startlimit;
  float n = span != 0.0f ? clamp01((motor.shaft_angle - startlimit) / span) : 0.5f;
  if (PONG_HANDLE_REVERSED) n = 1.0f - n;
  return (float)M_PI + PADDLE_HALF + n * ((float)M_PI - 2.0f * PADDLE_HALF);
}

// (with s_lock held)
static void centreBall()
{
  s_bx = 0.0f;
  s_by = 0.0f;
  s_flyingOut = false;
}

// (with s_lock held)
static void resetGame(int64_t now)
{
  memset(s_score, 0, sizeof(s_score));
  s_phase = PONG_SERVE;
  s_phaseUs = now;
  centreBall();
  s_serveTo = esp_random() & 1;
}

// (with s_lock held)
static void forgetOpponent()
{
  s_haveOpponent = false;
  s_host = true;
  s_phase = PONG_WAITING;
  s_seenValid = false;
}

void pongStart()
{
  portENTER_CRITICAL(&s_lock);
  forgetOpponent();
  memset(s_hits, 0, sizeof(s_hits));
  memset(s_misses, 0, sizeof(s_misses));
  portEXIT_CRITICAL(&s_lock);
  esp_wifi_get_mac(WIFI_IF_STA, s_myMac);
  pongBuzzUntilUs = 0;
  pongActive = true;
  ESP_LOGI(TAG, "Looking for another player");
}

void pongStop()
{
  if (!pongActive) return;
  pongActive = false;
  pongBuzzUntilUs = 0;
  s_endedUs = esp_timer_get_time();
  ESP_LOGI(TAG, "Left the game");
}

bool pongHoldsLink()
{
  return pongActive || esp_timer_get_time() - s_endedUs < PONG_LINK_HOLD_US;
}

bool pongOnRecv(const uint8_t *mac, const uint8_t *data, int len)
{
  if (len != (int)sizeof(pong_frame_t) || data[0] != PONG_MAGIC) {
    return false;
  }
  if (!pongActive || data[1] != PONG_VERSION) {
    return true;   // a Pong frame, but not for us now (or from other firmware)
  }
  int64_t now = esp_timer_get_time();
  portENTER_CRITICAL(&s_lock);
  if (!s_haveOpponent) {
    // The first other player heard is the one we play
    memcpy(s_oppMac, mac, ESP_NOW_ETH_ALEN);
    s_haveOpponent = true;
    s_host = memcmp(s_myMac, mac, ESP_NOW_ETH_ALEN) < 0;
    s_seenValid = false;
    if (s_host) resetGame(now);
  }
  if (memcmp(mac, s_oppMac, ESP_NOW_ETH_ALEN) == 0) {
    memcpy(&s_oppFrame, data, sizeof(s_oppFrame));
    s_oppHeardUs = now;
  }
  portEXIT_CRITICAL(&s_lock);
  return true;
}

// The ball has met paddle 'side' (0 host, 1 guest) at rim angle 'phi', 'off' (radians) from the
// paddle's centre (with s_lock held)
static void bounce(int side, float phi, float off)
{
  float nx = cosf(phi), ny = sinf(phi);
  float dot = s_vx * nx + s_vy * ny;
  float vx = s_vx - 2.0f * dot * nx, vy = s_vy - 2.0f * dot * ny;   // mirror off the rim
  float reach = PADDLE_HALF + BALL_R;
  float a = atan2f(vy, vx) - (off / reach) * BALL_ENGLISH_DEG * DEG;
  // Leave towards the other half, at least BALL_MIN_DEG off the middle line
  float lo = BALL_MIN_DEG * DEG, hi = (float)M_PI - lo;
  if (side == 1) {   // the guest's paddle is at the top: head down
    lo = -hi;
    hi = -BALL_MIN_DEG * DEG;
  }
  a = angleDiff(a, 0.0f);
  if (a < lo || a > hi) {
    a = cosf(a) >= 0.0f ? (side == 0 ? lo : hi) : (side == 0 ? hi : lo);
  }
  s_speed = fminf(s_speed * BALL_SPEED_UP, BALL_SPEED_MAX);
  s_vx = s_speed * cosf(a);
  s_vy = s_speed * sinf(a);
  float r = 1.0f - BALL_R - 0.001f;   // back just inside the face
  s_bx = r * nx;
  s_by = r * ny;
}

// One step of the game, on the host (with s_lock held)
static void hostStep(int64_t now, float dt)
{
  float pads[2] = {s_myPaddleWorld, angleFromU16(s_oppFrame.paddle)};
  switch (s_phase) {
    case PONG_WAITING:
      resetGame(now);
      break;
    case PONG_SERVE:
      centreBall();
      if (now - s_phaseUs >= PONG_SERVE_US) {
        s_speed = BALL_SPEED_START;
        float spread = ((esp_random() % 2001) / 1000.0f - 1.0f) * BALL_SERVE_DEG * DEG;
        float a = (s_serveTo == 0 ? -0.5f : 0.5f) * (float)M_PI + spread;
        s_vx = s_speed * cosf(a);
        s_vy = s_speed * sinf(a);
        s_phase = PONG_PLAY;
        s_phaseUs = now;
      }
      break;
    case PONG_PLAY: {
      float prevR = hypotf(s_bx, s_by);
      s_bx += s_vx * dt;
      s_by += s_vy * dt;
      float r = hypotf(s_bx, s_by);
      if (!s_flyingOut && prevR + BALL_R < 1.0f && r + BALL_R >= 1.0f) {
        // Reached the rim this step: a hit if a paddle is there (either, near the middle line)
        float phi = atan2f(s_by, s_bx);
        float reach = PADDLE_HALF + BALL_R;
        int side = -1;
        float off = 0.0f;
        for (int i = 0; i < 2; i++) {
          float d = angleDiff(phi, pads[i]);
          if (fabsf(d) <= reach && (side < 0 || fabsf(d) < fabsf(off))) {
            side = i;
            off = d;
          }
        }
        if (side >= 0) {
          bounce(side, phi, off);
          s_hits[side]++;
        } else {
          s_flyingOut = true;
          s_outSide = s_by < 0.0f ? 0 : 1;   // whose half it left by
        }
      }
      if (s_flyingOut && r - BALL_R > BALL_OUT_R) {
        int missed = s_outSide;
        s_misses[missed]++;
        s_score[1 - missed]++;
        s_serveTo = missed;   // the next serve goes to whoever missed
        s_phase = PONG_POINT;
        s_phaseUs = now;
        centreBall();
      }
      break;
    }
    case PONG_POINT:
      if (now - s_phaseUs >= PONG_POINT_US) {
        bool over = s_score[0] >= PONG_WIN_SCORE || s_score[1] >= PONG_WIN_SCORE;
        s_phase = over ? PONG_OVER : PONG_SERVE;
        s_phaseUs = now;
        centreBall();
      }
      break;
    case PONG_OVER:
      if (now - s_phaseUs >= PONG_OVER_US) {
        resetGame(now);
      }
      break;
  }
}

void pongTick()
{
  static int64_t lastSendUs = 0;
  if (!pongActive) {
    return;
  }
  int64_t now = esp_timer_get_time();
  if (now - lastSendUs < PONG_SEND_US) {
    return;
  }
  float dt = (now - lastSendUs) / 1e6f;
  if (dt > 0.03f) dt = 0.03f;   // after a stall, don't jump the ball far
  lastSendUs = now;

  if (!s_peerAdded) {
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, BROADCAST_MAC, ESP_NOW_ETH_ALEN);
    peer.channel = 0;   // the current one: the link's
    peer.ifidx = WIFI_IF_STA;
    esp_err_t err = esp_now_add_peer(&peer);
    if (err != ESP_OK && err != ESP_ERR_ESPNOW_EXIST) {
      ESP_LOGE(TAG, "esp_now_add_peer (broadcast) failed: %s", esp_err_to_name(err));
      return;
    }
    s_peerAdded = true;
  }

  float own = ownPaddle();
  pong_frame_t out = {};
  out.magic = PONG_MAGIC;
  out.version = PONG_VERSION;
  int64_t buzzUntil = 0;

  portENTER_CRITICAL(&s_lock);
  if (s_haveOpponent && now - s_oppHeardUs > PONG_OPPONENT_TIMEOUT_US) {
    forgetOpponent();
  }
  // The guest's view is the world turned half round
  s_myPaddleWorld = s_host ? own : wrapAngle(own + (float)M_PI);
  if (s_haveOpponent && s_host) {
    hostStep(now, dt);
  }

  static uint8_t seq = 0;
  out.seq = seq++;
  out.paddle = angleToU16(s_myPaddleWorld);
  if (s_host) {
    out.phase = s_phase;
    out.ball_x = posToU16(s_bx);
    out.ball_y = posToU16(s_by);
    memcpy(out.score, s_score, sizeof(out.score));
    memcpy(out.hits, s_hits, sizeof(out.hits));
    memcpy(out.misses, s_misses, sizeof(out.misses));
  }

  // This handle's buzz, from its own side's counts (the host's own, or the host's frame)
  if (s_haveOpponent) {
    int side = s_host ? 0 : 1;
    uint8_t hits = s_host ? s_hits[side] : s_oppFrame.hits[side];
    uint8_t misses = s_host ? s_misses[side] : s_oppFrame.misses[side];
    if (s_seenValid) {
      if (misses != s_seenMisses) buzzUntil = now + PONG_BUZZ_MISS_US;
      else if (hits != s_seenHits) buzzUntil = now + PONG_BUZZ_HIT_US;
    }
    s_seenHits = hits;
    s_seenMisses = misses;
    s_seenValid = true;
  }
  portEXIT_CRITICAL(&s_lock);

  if (buzzUntil != 0) {
    pongBuzzUntilUs = buzzUntil;
  }
  esp_now_send(BROADCAST_MAC, (const uint8_t *)&out, sizeof(out));   // a lost frame is made good by the next
}

PongView pongView()
{
  PongView v = {};
  portENTER_CRITICAL(&s_lock);
  bool host = s_host || !s_haveOpponent;
  float bx, by, theirs;
  uint8_t score[2];
  if (host) {
    v.phase = s_haveOpponent ? s_phase : PONG_WAITING;
    bx = s_bx;
    by = s_by;
    memcpy(score, s_score, sizeof(score));
  } else {
    v.phase = (PongPhase)s_oppFrame.phase;
    bx = posFromU16(s_oppFrame.ball_x);
    by = posFromU16(s_oppFrame.ball_y);
    memcpy(score, s_oppFrame.score, sizeof(score));
  }
  theirs = s_haveOpponent ? angleFromU16(s_oppFrame.paddle) : 0.5f * (float)M_PI;
  float mine = s_myPaddleWorld;
  v.opponent = s_haveOpponent;
  portEXIT_CRITICAL(&s_lock);

  // The guest sees the world turned half round, its own half at the bottom
  int side = host ? 0 : 1;
  if (side == 1) {
    bx = -bx;
    by = -by;
    mine += (float)M_PI;
    theirs += (float)M_PI;
  }
  v.ballX = bx;
  v.ballY = by;
  v.myPaddle = wrapAngle(mine);
  v.theirPaddle = wrapAngle(theirs);
  v.myScore = score[side];
  v.theirScore = score[1 - side];
  return v;
}
