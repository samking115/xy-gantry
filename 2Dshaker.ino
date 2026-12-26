/*

  2D Shaker
  2026 Sam King - 301 880 6277 samkingsim@gmail.com

  wiring:
    shield socket x -> left y motor   (step d2, dir d5)   switch on d9
    shield socket y -> right y motor  (step d3, dir d6)   switch on d10
    shield socket z -> the x motor    (step d4, dir d7)   switch on d11
    enable pin is d8, active low
*/


// ------- ADJUSTABLE VARIABLES BELOW --------
// how far out from home it parks after homing, in inches - default 6
float center_inches = 6.0;

// limit - it will never travel farther than this many inches from home - default 12
float max_travel_inches = (center_inches * 2.0) - 2.0;

// speeds - bigger number = faster. if the motors ever
// start clicking/skipping instead of moving smoothly, bring max_speed down
float max_speed = 7000.0;    // fastest it'll ever go - default 7000
float min_speed = 1500.0;    // slowest it'll ever coast at - default 1500

// how sharply it speeds up and slows down. higher = snappier and 
// more sudden, lower = smoother and more fluid
float acceleration = 60000.0;

// how long (in seconds) it holds one direction before picking a new
// random one. smaller numbers = twitchier and more erratic,
// bigger numbers = longer smooth sweeps
float shortest_direction_hold_seconds = 0.08;
float longest_direction_hold_seconds  = 0.4;

// if a motor ever runs toward the wrong end during homing (after wiring changes), flip
// its setting here from false to true (or back)
bool x_motor_reversed  = false;
bool y_motors_reversed = false;

// calibration number - how many motor steps it takes to move the carriage roughly one inch
// this can be changed if you need more accurate movement. right now, its a rough estimate only used for end stops
long steps_per_inch = 4000;



//arduino pins
#define y1_step_pin 2
#define y1_dir_pin  5
#define y2_step_pin 3
#define y2_dir_pin  6
#define x_step_pin  4
#define x_dir_pin   7
#define enable_pin  8

#define lim_y1 9
#define lim_y2 10
#define lim_x  11

#define y1_mask B00000100    // d2
#define y2_mask B00001000    // d3
#define y_mask  B00001100    // d2 + d3 together
#define x_mask  B00010000    // d4
#define all_mask (y_mask | x_mask)

//calculations from adjustable variables
long center_steps      = (long)(center_inches * steps_per_inch);
long max_travel_steps  = (long)(max_travel_inches * steps_per_inch);

const bool x_pos_level = x_motor_reversed  ? false : true;
const bool y_pos_level = y_motors_reversed ? false : true;

const unsigned long min_hold = (unsigned long)(shortest_direction_hold_seconds * 1000000.0);
const unsigned long max_hold = (unsigned long)(longest_direction_hold_seconds  * 1000000.0);

// homing speeds
const long home_max_steps = (long)(13.5 * steps_per_inch); //give up on homing if no click after this far
const long backoff_steps  = (long)(0.10 * steps_per_inch);

const int home_start_us = 900;
const int home_fast_us  = 150;
const int home_slow_us  = 700;
const long home_ramp    = 400;

const int  center_cruise_us = 220;
const long center_ramp      = 500;

const unsigned long ctrl_us = 2000;   
const long margin = 700;              

struct axis {
  float v, target;
  long pos;
  unsigned long next_step, next_change;
  bool moving_pos;
  uint8_t step_mask, dir_a, dir_b;
  bool pos_level;
};

axis ax = { 0, 0, 0, 0, 0, true, x_mask, x_dir_pin,  255,         x_pos_level };
axis ay = { 0, 0, 0, 0, 0, true, y_mask, y1_dir_pin, y2_dir_pin,  y_pos_level };

unsigned long next_ctrl = 0;

void setup() {
  Serial.begin(9600);

  pinMode(y1_step_pin, OUTPUT); pinMode(y1_dir_pin, OUTPUT);
  pinMode(y2_step_pin, OUTPUT); pinMode(y2_dir_pin, OUTPUT);
  pinMode(x_step_pin, OUTPUT);  pinMode(x_dir_pin, OUTPUT);
  pinMode(enable_pin, OUTPUT);

  pinMode(lim_y1, INPUT_PULLUP);
  pinMode(lim_y2, INPUT_PULLUP);
  pinMode(lim_x,  INPUT_PULLUP);

  digitalWrite(enable_pin, LOW);
  delay(1600);

  Serial.println(F("homing..."));
  if (!home_all()) fault(F("homing failed, check above for which switch"));
  Serial.println(F("homed, heading to center"));

  move_to_center();

  ax.pos = center_steps;
  ay.pos = center_steps;
  ax.v = 0;
  ay.v = 0;
  set_dir(ax, true);
  set_dir(ay, true);
  ax.target = min_speed;
  ay.target = min_speed;

  randomSeed(analogRead(A0));
  Serial.println(F("shaking"));
}

void loop() {
  unsigned long now = micros();

  if ((long)(now - next_ctrl) >= 0) {
    next_ctrl = now + ctrl_us;

    // a switch tripping now means something's wrong, halt
    if (hit(lim_y1) || hit(lim_y2) || hit(lim_x)) fault(F("limit switch hit while shaking"));

    control_axis(ax, now);
    control_axis(ay, now);
  }

  step_axis(ax, now);
  step_axis(ay, now);
}

// ============================ homing ============================

struct home_axis {
  uint8_t mask, dir_pin, lim_pin;
  bool pos_level;
  bool done;
  const char *name;
};

home_axis hm[3] = {
  { y1_mask, y1_dir_pin, lim_y1, y_pos_level, false, "left y"  },
  { y2_mask, y2_dir_pin, lim_y2, y_pos_level, false, "right y" },
  { x_mask,  x_dir_pin,  lim_x,  x_pos_level, false, "x"       }
};

bool hit(uint8_t pin) { return digitalRead(pin) == LOW; }

void pulse_mask(uint8_t mask, int half_us) {
  PORTD |=  mask;
  delayMicroseconds(4);
  PORTD &= ~mask;
  delayMicroseconds(half_us);
}

void set_all_dir(bool positive) {
  for (int i = 0; i < 3; i++)
    digitalWrite(hm[i].dir_pin, positive ? hm[i].pos_level : !hm[i].pos_level);
  delayMicroseconds(10);
}

void move_all_ramped(bool positive, long steps, int start_us, int cruise_us, long ramp_wanted) {
  set_all_dir(positive);
  long ramp = min(ramp_wanted, steps / 2);
  for (long i = 0; i < steps; i++) {
    int d;
    if (i < ramp)                d = map(i, 0, ramp, start_us, cruise_us);
    else if (i >= steps - ramp)  d = map(steps - i, 0, ramp, start_us, cruise_us);
    else                         d = cruise_us;
    pulse_mask(all_mask, d);
  }
}

bool seek_all(int start_us, int fast_us, long ramp, long max_steps) {
  for (int i = 0; i < 3; i++) hm[i].done = false;
  set_all_dir(false);

  long n = 0;
  while (true) {
    uint8_t mask = 0;
    for (int i = 0; i < 3; i++) {
      if (hm[i].done) continue;
      if (hit(hm[i].lim_pin)) hm[i].done = true;
      else                    mask |= hm[i].mask;
    }
    if (mask == 0) return true;
    if (++n > max_steps) return false;

    int d = (n < ramp) ? map(n, 0, ramp, start_us, fast_us) : fast_us;
    pulse_mask(mask, d);
  }
}

bool retreat_all(long steps, int start_us, int cruise_us) {
  move_all_ramped(true, steps, start_us, cruise_us, 200);

  long n = 0;
  while (hit(lim_y1) || hit(lim_y2) || hit(lim_x)) {
    if (++n > steps * 5) return false;
    pulse_mask(all_mask, cruise_us);
  }
  return true;
}

void report_stuck() {
  for (int i = 0; i < 3; i++)
    if (!hm[i].done) { Serial.print(F("  never triggered: ")); Serial.println(hm[i].name); }
}

bool home_all() {
  if (hit(lim_y1) || hit(lim_y2) || hit(lim_x))
    if (!retreat_all(backoff_steps, home_slow_us, home_slow_us)) return false;

  if (!seek_all(home_start_us, home_fast_us, home_ramp, home_max_steps)) {
    report_stuck();
    return false;
  }

  if (!retreat_all(backoff_steps * 3, home_fast_us, home_fast_us)) return false;

  if (!seek_all(home_slow_us, home_slow_us, 1, backoff_steps * 6)) {
    report_stuck();
    return false;
  }

  return retreat_all(backoff_steps, home_slow_us, home_slow_us);
}

void fault(const __FlashStringHelper *msg) {
  digitalWrite(enable_pin, HIGH);
  Serial.print(F("fault: "));
  Serial.println(msg);
  Serial.println(F("halted, fix it and hit reset"));
  while (true) { }
}

void move_to_center() {
  center_steps = (long)(center_inches * steps_per_inch);
  move_all_ramped(true, center_steps, home_slow_us, center_cruise_us, center_ramp);
}

// shake motion

float rand_speed() {
  return min_speed + (max_speed - min_speed) * (random(0, 1001) / 1000.0);
}

void set_dir(axis &a, bool positive) {
  a.moving_pos = positive;
  bool lvl = positive ? a.pos_level : !a.pos_level;
  digitalWrite(a.dir_a, lvl);
  if (a.dir_b != 255) digitalWrite(a.dir_b, lvl);
}

void control_axis(axis &a, unsigned long now) {
  if ((long)(now - a.next_change) >= 0) {
    a.target = rand_speed() * (random(0, 2) ? 1.0 : -1.0);
    a.next_change = now + random(min_hold, max_hold);
  }

  if (a.pos > max_travel_steps - margin && a.target > 0) a.target = -rand_speed();
  if (a.pos < margin                    && a.target < 0) a.target =  rand_speed();

  const float dv = acceleration * (ctrl_us / 1000000.0);
  if (a.v < a.target) a.v = min(a.v + dv, a.target);
  else                a.v = max(a.v - dv, a.target);
}

void step_axis(axis &a, unsigned long now) {
  if ((long)(now - a.next_step) < 0) return;

  float av = fabs(a.v);
  if (av < 30.0) { a.next_step = now + 500; return; }

  bool want_pos = (a.v > 0);
  if (want_pos != a.moving_pos) set_dir(a, want_pos);

  if ((want_pos && a.pos >= max_travel_steps) || (!want_pos && a.pos <= 0)) {
    a.v = 0;
    a.next_step = now + 500;
    return;
  }

  PORTD |=  a.step_mask;
  delayMicroseconds(4);
  PORTD &= ~a.step_mask;

  a.pos += want_pos ? 1 : -1;
  a.next_step = now + (unsigned long)(1000000.0 / av);
}