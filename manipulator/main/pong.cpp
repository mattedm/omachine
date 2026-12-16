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
#define PONG_VERSION 1

// Flip if moving the handle moves the paddle the wrong way across the screen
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

// Ball speed along the field (field lengths per second), sped up on every hit
#define BALL_SPEED_START 0.7f
#define BALL_SPEED_UP    1.06f
#define BALL_SPEED_MAX   2.2f
#define BALL_MAX_VX      1.0f      // across (field widths per second), off a paddle's very edge
#define BALL_SERVE_VX    0.4f      // a serve goes up to this much across, at random

// Ball half-size and the paddle faces, in world units
#define BALL_RX (PONG_BALL_PX * 0.5f / PONG_FIELD_W_PX)
#define BALL_RY (PONG_BALL_PX * 0.5f / PONG_FIELD_H_PX)
#define PADDLE_FACE (2.0f * PONG_PADDLE_PX / PONG_FIELD_H_PX)   // from its own end

typedef struct __attribute__((packed)) {
  uint8_t  magic;       // PONG_MAGIC
  uint8_t  version;     // PONG_VERSION
  uint8_t  seq;
  uint8_t  phase;       // PongPhase (host's)
  uint16_t paddle;      // the sender's paddle centre, world x, 0..65535
  uint16_t ball_x;      // host's ball, world, 0..65535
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
static float s_myPaddleWorld = 0.5f;
// The game, run by the host
static PongPhase s_phase = PONG_WAITING;
static int64_t s_phaseUs = 0;
static float s_bx = 0.5f, s_by = 0.5f, s_vx = 0.0f, s_vy = 0.0f, s_speed = BALL_SPEED_START;
static uint8_t s_score[2], s_hits[2], s_misses[2];
static int s_serveTo = 0;   // 0 the host, 1 the guest
// This handle's own hit and miss counts last seen, for its buzz
static bool s_seenValid = false;
static uint8_t s_seenHits = 0, s_seenMisses = 0;

static float clamp01(float v) { return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v); }
static uint16_t toU16(float v) { return (uint16_t)lroundf(clamp01(v) * 65535.0f); }
static float fromU16(uint16_t v) { return v / 65535.0f; }

// Where this handle puts its own paddle, across its own screen
static float ownPaddle()
{
  float span = endlimit - startlimit;
  float n = span != 0.0f ? clamp01((motor.shaft_angle - startlimit) / span) : 0.5f;
  if (PONG_HANDLE_REVERSED) n = 1.0f - n;
  return PONG_PADDLE_HALF + n * (1.0f - 2.0f * PONG_PADDLE_HALF);
}

// (with s_lock held)
static void resetGame(int64_t now)
{
  memset(s_score, 0, sizeof(s_score));
  s_phase = PONG_SERVE;
  s_phaseUs = now;
  s_bx = 0.5f;
  s_by = 0.5f;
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
    return true;   // a Pong frame, but not for us now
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

// The ball leaves a paddle at 'pad' going 'dir' along the field; further from the paddle's centre,
// more across (with s_lock held)
static void bounce(float pad, float dir)
{
  s_speed = fminf(s_speed * BALL_SPEED_UP, BALL_SPEED_MAX);
  float off = (s_bx - pad) / (PONG_PADDLE_HALF + BALL_RX);
  off = off < -1.0f ? -1.0f : (off > 1.0f ? 1.0f : off);
  s_vx = off * BALL_MAX_VX;
  s_vy = dir * s_speed;
}

// One step of the game, on the host (with s_lock held)
static void hostStep(int64_t now, float dt)
{
  float hostPad = s_myPaddleWorld;
  float guestPad = fromU16(s_oppFrame.paddle);
  switch (s_phase) {
    case PONG_WAITING:
      resetGame(now);
      break;
    case PONG_SERVE:
      s_bx = 0.5f;
      s_by = 0.5f;
      if (now - s_phaseUs >= PONG_SERVE_US) {
        s_speed = BALL_SPEED_START;
        s_vy = s_serveTo == 0 ? -s_speed : s_speed;
        s_vx = ((esp_random() % 2001) / 1000.0f - 1.0f) * BALL_SERVE_VX;
        s_phase = PONG_PLAY;
        s_phaseUs = now;
      }
      break;
    case PONG_PLAY: {
      float prevBy = s_by;
      s_bx += s_vx * dt;
      s_by += s_vy * dt;
      if (s_bx < BALL_RX) { s_bx = BALL_RX; s_vx = fabsf(s_vx); }
      if (s_bx > 1.0f - BALL_RX) { s_bx = 1.0f - BALL_RX; s_vx = -fabsf(s_vx); }
      int missed = -1;
      if (s_vy < 0.0f) {
        // towards the host: a hit if it crossed the face over the paddle this step
        if (prevBy - BALL_RY >= PADDLE_FACE && s_by - BALL_RY <= PADDLE_FACE &&
            fabsf(s_bx - hostPad) <= PONG_PADDLE_HALF + BALL_RX) {
          s_by = PADDLE_FACE + BALL_RY;
          bounce(hostPad, 1.0f);
          s_hits[0]++;
        } else if (s_by + BALL_RY < 0.0f) {
          missed = 0;
        }
      } else {
        if (prevBy + BALL_RY <= 1.0f - PADDLE_FACE && s_by + BALL_RY >= 1.0f - PADDLE_FACE &&
            fabsf(s_bx - guestPad) <= PONG_PADDLE_HALF + BALL_RX) {
          s_by = 1.0f - PADDLE_FACE - BALL_RY;
          bounce(guestPad, -1.0f);
          s_hits[1]++;
        } else if (s_by - BALL_RY > 1.0f) {
          missed = 1;
        }
      }
      if (missed >= 0) {
        s_misses[missed]++;
        s_score[1 - missed]++;
        s_serveTo = missed;   // the next serve goes to whoever missed
        s_phase = PONG_POINT;
        s_phaseUs = now;
      }
      break;
    }
    case PONG_POINT:
      if (now - s_phaseUs >= PONG_POINT_US) {
        bool over = s_score[0] >= PONG_WIN_SCORE || s_score[1] >= PONG_WIN_SCORE;
        s_phase = over ? PONG_OVER : PONG_SERVE;
        s_phaseUs = now;
        s_bx = 0.5f;
        s_by = 0.5f;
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
  if (dt > 0.03f) dt = 0.03f;   // after a stall, don't jump the ball through a paddle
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
  s_myPaddleWorld = s_host ? own : 1.0f - own;
  if (s_haveOpponent && s_host) {
    hostStep(now, dt);
  }

  static uint8_t seq = 0;
  out.seq = seq++;
  out.paddle = toU16(s_myPaddleWorld);
  if (s_host) {
    out.phase = s_phase;
    out.ball_x = toU16(s_bx);
    out.ball_y = toU16(s_by);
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
    bx = fromU16(s_oppFrame.ball_x);
    by = fromU16(s_oppFrame.ball_y);
    memcpy(score, s_oppFrame.score, sizeof(score));
  }
  theirs = s_haveOpponent ? fromU16(s_oppFrame.paddle) : 0.5f;
  float mine = s_myPaddleWorld;
  v.opponent = s_haveOpponent;
  portEXIT_CRITICAL(&s_lock);

  // The guest sees the world turned round, its own end at the bottom
  int side = host ? 0 : 1;
  if (side == 1) {
    bx = 1.0f - bx;
    by = 1.0f - by;
    mine = 1.0f - mine;
    theirs = 1.0f - theirs;
  }
  v.ballX = bx;
  v.ballY = by;
  v.myPaddle = mine;
  v.theirPaddle = theirs;
  v.myScore = score[side];
  v.theirScore = score[1 - side];
  return v;
}
