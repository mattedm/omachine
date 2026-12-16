// SPDX-FileCopyrightText: 2026 MattEdm
// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * Pong between two manipulators, started from the menu on both. No controller is involved: the two
 * handles find each other over ESP-NOW broadcast, on the link's channel. The field is the round
 * screen. Each handle is an arc of a paddle on the rim (its place between the end stops slides the
 * paddle round its own half), and buzzes when the ball hits it or gets past it.
 *
 * The handle with the lower MAC is the host: it runs the ball and sends the whole game every
 * PONG_SEND_US; the other only sends its paddle. The world is a circle of radius 1 (the paddles'
 * inner face) centred on 0,0, y up: the host's half is y < 0 and the guest's y > 0. Each screen
 * shows the world turned so that its own half is at the bottom.
 *
 * While Pong runs (and for a moment after) the handle doesn't answer the controller, which then
 * takes the link as lost and holds the machine, as it does for any link loss.
 */
#pragma once

#include <stdint.h>

// Field on the 240 px round screen, in pixels from its centre
#define PONG_FIELD_R_PX     108   // the paddles' inner face: world radius 1
#define PONG_PADDLE_PX      7     // paddle thickness, outwards from the face
#define PONG_RIM_R_PX       118   // the field's outline
#define PONG_BALL_PX        6
#define PONG_PADDLE_HALF_DEG 22   // half a paddle's arc, in degrees (a half is 180)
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

// The game as this handle's screen shows it, in the world's units turned so that this player's
// half is at the bottom: ball -1..1 from the centre, x right and y up; paddle centres as angles
// (radians, anticlockwise from the right): mine between pi and 2 pi, theirs between 0 and pi
typedef struct {
  bool opponent;          // another player is there
  PongPhase phase;
  float ballX, ballY;
  float myPaddle, theirPaddle;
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
