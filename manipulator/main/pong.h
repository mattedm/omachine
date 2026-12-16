// SPDX-FileCopyrightText: 2026 MattEdm
// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * Pong between two manipulators, started from the menu on both. No controller is involved: the two
 * handles find each other over ESP-NOW broadcast, on the link's channel. Each handle is a paddle
 * (its place between the end stops moves the paddle across the screen), and buzzes when the ball
 * hits it or gets past it.
 *
 * The handle with the lower MAC is the host: it runs the ball and sends the whole game every
 * PONG_SEND_US; the other only sends its paddle. In the world, the host's end is y = 0 and the
 * guest's y = 1; each screen shows the world turned so that its own end is at the bottom.
 *
 * While Pong runs (and for a moment after) the handle doesn't answer the controller, which then
 * takes the link as lost and holds the machine, as it does for any link loss.
 */
#pragma once

#include <stdint.h>

// Field on the screen, in pixels (fits inside the 240 px round display)
#define PONG_FIELD_W_PX   140
#define PONG_FIELD_H_PX   190
#define PONG_BALL_PX      6
#define PONG_PADDLE_PX    4     // paddle thickness; it sits PONG_PADDLE_PX from its end of the field
#define PONG_PADDLE_HALF  0.125f  // half a paddle's width, as a share of the field's width
#define PONG_WIN_SCORE    5

// The buzz: the motor pushes the handle one way then the other every PONG_BUZZ_HALF_PERIOD_US
#define PONG_BUZZ_RAD            0.4f
#define PONG_BUZZ_VOLTS          3.0f
#define PONG_BUZZ_HALF_PERIOD_US 15000

typedef enum : uint8_t {
  PONG_WAITING,   // no other player yet
  PONG_SERVE,     // ball in the middle, about to go
  PONG_PLAY,
  PONG_POINT,     // someone just missed
  PONG_OVER,      // someone reached PONG_WIN_SCORE; a new game starts by itself
} PongPhase;

// The game as this handle's screen shows it: positions 0..1, x across the field from the left,
// y along it from this player's end
typedef struct {
  bool opponent;          // another player is there
  PongPhase phase;
  float ballX, ballY;
  float myPaddle, theirPaddle;   // paddle centres, x
  uint8_t myScore, theirScore;
} PongView;

extern volatile bool pongActive;          // set by pongStart, cleared by pongStop
extern volatile int64_t pongBuzzUntilUs;  // the motor buzzes the handle until this esp_timer time

void pongStart();   // from the menu: start looking for the other player
void pongStop();    // leave the game
// True while the link mustn't answer the controller: Pong is running, or ended too recently for
// the controller to have noticed the link was gone (it then resets its counters on reconnecting,
// so presses made during the game don't reach it)
bool pongHoldsLink();
// From the ESP-NOW receive callback: true if the frame was a Pong frame (handled here)
bool pongOnRecv(const uint8_t *mac, const uint8_t *data, int len);
// From the link task, as often as it runs: sends this handle's frame and moves the ball
void pongTick();
PongView pongView();
