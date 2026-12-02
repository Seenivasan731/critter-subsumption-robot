"""
Critter - a 10-behaviour subsumption robot
Webots R2023b, e-puck (version 2), Python. Behavioural Robotics, University of Hertfordshire.

A small creature lives in a 1.5 m x 1.5 m garden arena: grass (green floor = food),
a pond (blue floor = water), rocks, two trees, a nest (yellow straw bed + night-lamp),
three traffic-cone checkpoints, two purple rubber ducks and a pink ball (things to
photograph) and a red cat (predator). Day turns into night part-way through the run.

SUBSUMPTION ARCHITECTURE - fixed priority, the highest layer that wants control wins and
suppresses (S) every layer below it. Data only flows down/towards the motors, never up.

  HIGH-PRIORITY LEVEL (chosen)        trigger                     action
    L9  Flee predator                 cat close (big red blob)    "EEK!" jump back, zig-zag escape
    L8  Dizzy                         a flee has just ended       wobble, rainbow LEDs
    L7  Nocturnal homing              dark for 3 s                go to the nest, wait, then sleep
    L6  Curiosity photographer        duck / ball in view         approach, frame, flash, save photo
    L5  Patrol checkpoints            free (day, no needs)        visit the 3 cones, scan each one
  LOW-PRIORITY LEVEL (given in the brief; order may be swapped, must stay low)
    L4  Avoid obstacles               front IR > 120              turn away (latched)
    L3  Sleep                         tired >= 80                 stop and rest
    L2  Search water + drink          thirst >= 70                find blue, stop, drink
    L1  Search food + eat             hunger >= 70                find green, stop, eat
    L0  Wander                        always                      gentle random curves

Anti-shaking: hysteresis, latching, motor smoothing. Path integration: compass + encoders.
The supervisor is used ONLY for the label, test logging and animating the environment
(cat, day/night); behaviours use only the robot's own sensors.
"""
import math, os, random
from controller import Supervisor

# ----------------------------------------------------------------- constants
MAX_SPEED = 6.28                         # rad/s, e-puck wheel limit
SEED = int(os.environ.get("CRITTER_SEED", "2"))     # seed 2 (video run): all 10 layers by about 186 s
TEST_MODE = os.environ.get("CRITTER_TEST") == "1"      # used only for automatic testing
WHEEL_RADIUS = 0.020
START_POSE = (0.20, -0.10, math.pi)      # x, y, heading where the critter starts
HOME = (-0.56, -0.56)                    # centre of the straw bed (nest)
CHECKPOINTS = [((0.05, 0.67), (0.05, 0.54)),   # (cone position, spot to stand at)
               ((0.62, 0.50), (0.52, 0.42)),
               ((0.67, -0.45), (0.54, -0.42))]
IR_ON, IR_OFF = 120.0, 90.0              # obstacle on above ~5 cm, off below ~6 cm (hysteresis)
# drives (0-100): start, rise per second, trigger. A need turns ON at its trigger
# and OFF only when the drive is back to 0 (hysteresis).
HUNGER_START, HUNGER_RATE, HUNGER_TRIGGER = 20.0, 0.80, 70.0
THIRST_START, THIRST_RATE, THIRST_TRIGGER = 10.0, 0.60, 70.0
TIRED_START, TIRED_RATE, TIRED_TRIGGER = 0.0, 0.18, 80.0
TIRED_RATE_DARK = 2.0                    # gets sleepy fast once it is dark
EAT_RATE = DRINK_RATE = 8.0              # drive falls this fast while eating / drinking
REST_RATE = 2.0                          # tiredness falls this fast while sleeping
# night: upward light sensors with red / blue filters. Day = bright and white;
# night = dim (red < 90) or warm lamplight (blue/red < 0.8).
DARK_RED, DARK_RATIO, DAY_RED, DAY_RATIO = 90.0, 0.8, 120.0, 0.9
NIGHT_START, NIGHT_FADE, NIGHT_LENGTH, LAMP_INTENSITY = 150.0, 15.0, 110.0, 0.5
# colour classes seen by the cameras
NONE, GREEN, BLUE, YELLOW, RED, MAGENTA, PURPLE, ORANGE = range(8)
PHOTO_NAMES = {MAGENTA: "ball", PURPLE: "duck"}
L_WANDER, L_FOOD, L_WATER, L_SLEEP, L_AVOID = 0, 1, 2, 3, 4
L_PATROL, L_PHOTO, L_HOME, L_DIZZY, L_FLEE = 5, 6, 7, 8, 9


# ----------------------------------------------------------------- helpers
def clamp(v, lo=-MAX_SPEED, hi=MAX_SPEED):
    return max(lo, min(hi, v))


def classify(r, g, b):
    """Colour class of one pixel from its hue; grey/pale pixels (floor, stone) are NONE."""
    mx = max(r, g, b)
    d = mx - min(r, g, b)
    if mx < 50 or d < 0.38 * mx:
        return NONE
    if mx == r:
        h = (60.0 * (g - b) / d) % 360.0
    elif mx == g:
        h = 60.0 * ((b - r) / d + 2.0)
    else:
        h = 60.0 * ((r - g) / d + 4.0)
    for lo, hi, c in ((0, 13, RED), (345, 360, RED), (16, 33, ORANGE), (36, 70, YELLOW),
                      (85, 170, GREEN), (180, 235, BLUE), (248, 282, PURPLE), (290, 340, MAGENTA)):
        if lo <= h < hi:
            return c
    return NONE


def hsv_to_int(h):
    """Fully saturated colour for hue h (degrees) as 0xRRGGBB, for rainbow LEDs."""
    h %= 360
    x = int(255 * (1 - abs((h / 60.0) % 2 - 1)))
    r, g, b = [(255, x, 0), (x, 255, 0), (0, 255, x), (0, x, 255), (x, 0, 255), (255, 0, x)][int(h // 60)]
    return (r << 16) | (g << 8) | b


class Debounce:
    """A detection must hold for `on` frames to switch on and `off` frames to switch off."""
    def __init__(self, on=3, off=3):
        self.on, self.off, self.state, self.count = on, off, False, 0

    def update(self, raw):
        self.count = self.count + 1 if raw != self.state else 0
        if self.count >= (self.on if raw else self.off):
            self.state, self.count = raw, 0
        return self.state


class State:
    """Everything the layers know: sensor readings, drives and flags."""

def steer_to(err, base, gain=0.9):
    """Wheel speeds to steer towards err in [-1, 1] (negative = target on the left)."""
    return clamp(base * (1.0 + gain * err)), clamp(base * (1.0 - gain * err))


def go_towards(s, px, py, speed=0.5):
    """Drive towards (px, py) using the critter's own position estimate."""
    err = (math.atan2(py - s.y, px - s.x) - s.heading + math.pi) % (2 * math.pi) - math.pi
    if math.hypot(px - s.x, py - s.y) < 0.08:
        speed = 0.25                                  # nearly there: slow down
    if abs(err) > 0.5:                                # turn on the spot first
        sp = 0.3 * MAX_SPEED * (1 if err > 0 else -1)
        return -sp, sp
    return steer_to(clamp(-err * 1.5, -1, 1), speed * MAX_SPEED)


class TurnAway:
    """Obstacle reflex used inside some high layers: the turn direction is chosen
    once per blocked episode and kept, so the robot never flips left/right."""
    def __init__(self):
        self.direction, self.clear_since = None, None

    def act(self, s, speed=0.5):
        if self.direction is None:
            self.direction = 1 if s.ir_left >= s.ir_right else -1     # 1 = turn right
        sp = speed * MAX_SPEED * self.direction
        return sp, -sp

    def update(self, s):
        if s.ir_front > IR_OFF:
            self.clear_since = None
        elif self.clear_since is None:
            self.clear_since = s.t
        elif s.t - self.clear_since > 0.3:
            self.direction = None


class SearchPattern:
    """Search: scan on the spot (4.2 s), cruise straight (5 s), repeat."""
    def reset(self, s):
        self.phase, self.until, self.spin = "scan", s.t + 4.2, random.choice((-1, 1))

    def act(self, s):
        if s.t >= self.until:
            if self.phase == "scan":
                self.phase, self.until = "cruise", s.t + 5.0
            else:
                self.reset(s)
        sp = 0.3 * MAX_SPEED * self.spin
        return (sp, -sp) if self.phase == "scan" else (0.65 * MAX_SPEED, 0.65 * MAX_SPEED)


def free(s):
    """Free for optional activities: daytime and no active need."""
    return not (s.dark or s.hunger_need or s.thirst_need or s.tired_need)


class Layer:
    """Base class: wants(s) is the trigger, act(s) returns (left, right) wheel speeds."""
    level, name, led, smooth, thought = -1, "?", 0, True, ""


# ======================= LOW-PRIORITY LEVEL (given in the brief) =======================
class Wander(Layer):
    """L0 Wander - always active. Drives forward with a gentle random curve that
    changes only every 2-4 s (never every step, so it does not jitter)."""
    level, name, led, thought = L_WANDER, "WANDER", 0x303030, "la la la... just wandering"

    def __init__(self):
        self.curve, self.next_change = 0.0, 0.0

    def wants(self, s):
        return True

    def act(self, s):
        if s.t >= self.next_change:
            self.curve, self.next_change = random.uniform(-0.35, 0.35), s.t + random.uniform(2, 4)
        return 0.6 * MAX_SPEED * (1 + self.curve), 0.6 * MAX_SPEED * (1 - self.curve)


class Avoid(Layer):
    """L4 Avoid obstacles - trigger: front IR > IR_ON (released below IR_OFF).
    Turns on the spot away from the obstacle. LATCHED: the side is chosen once per
    episode and kept for at least 0.6 s; a new episode within 1 s turns the same way
    (no zig-zag in corners); wedged for more than 3 s -> back up 0.8 s."""
    level, name, led, thought = L_AVOID, "AVOID", 0xFF6000, "oops, something in the way!"

    def __init__(self):
        self.until, self.direction, self.started, self.backing_until = -1.0, None, 0.0, -1.0
        self.last_direction, self.last_end = 1, -10.0

    def wants(self, s):
        return s.obstacle or s.t < max(self.until, self.backing_until)

    def act(self, s):
        if self.direction is None:                    # new episode: choose a side ONCE
            near = s.t - self.last_end < 1.0
            self.direction = self.last_direction if near else (1 if s.ir_left >= s.ir_right else -1)
            self.until, self.started = s.t + 0.6, s.t
        if s.obstacle:
            self.until = max(self.until, s.t + 0.25)
        if s.t - self.started > 3.0 and s.obstacle:   # wedged: back up a little
            self.backing_until, self.started = s.t + 0.8, s.t + 0.8
        if s.t < self.backing_until:
            return -0.4 * MAX_SPEED, -0.4 * MAX_SPEED
        sp = 0.5 * MAX_SPEED * self.direction
        return sp, -sp

    def end_episode_if_idle(self, s, active):
        if not active and s.t >= self.until and self.direction is not None:
            self.last_direction, self.last_end, self.direction = self.direction, s.t, None


class SeekAndConsume(Layer):
    """Shared by L1 and L2: search for a floor colour, steer to it, then stop on it
    and consume until the drive is 0 (latched). L4 Avoid (above) turns it away from obstacles."""
    colour, drive, thought_search, thought_consume = NONE, "", "", ""

    def __init__(self):
        self.search, self.consuming, self.last_active_t = SearchPattern(), False, -100.0

    def wants(self, s):
        if not getattr(s, self.drive + "_need"):
            self.consuming = False
            return False
        return self.consuming or not s.path_blocked

    def act(self, s):
        if s.t - self.last_active_t > 5.0:            # a new search, not a short interruption
            self.search.reset(s)
        self.last_active_t = s.t
        self.consuming = self.consuming or s.floor_colour == self.colour
        if self.consuming:
            s.consuming, self.thought = self.drive, self.thought_consume
            return 0.0, 0.0
        self.thought = self.thought_search
        if s.floor_seen[self.colour]:
            return steer_to(s.floor_cx[self.colour], 0.55 * MAX_SPEED)
        return self.search.act(s)


class SearchFoodEat(SeekAndConsume):
    """L1 Search food + Eat (one behaviour) - trigger: hungry. Finds green grass with
    the front camera (floor rows only), stops on it and eats (LED green)."""
    level, name, led, colour, drive = L_FOOD, "SEARCH FOOD / EAT", 0x00C000, GREEN, "hunger"
    thought_search, thought_consume = "tummy rumbling... where is the grass?", "nom nom nom"


class SearchWaterDrink(SeekAndConsume):
    """L2 Search water + Drink (one behaviour) - trigger: thirsty. Same as L1 with the
    blue pond. Above L1: thirst is more urgent than hunger (LED blue)."""
    level, name, led, colour, drive = L_WATER, "SEARCH WATER / DRINK", 0x0060FF, BLUE, "thirst"
    thought_search, thought_consume = "so thirsty... need water", "slurp slurp slurp"


class Sleep(Layer):
    """L3 Sleep - trigger: tired. Suppresses with a stop command (0, 0) until tired is 0;
    purple LEDs pulse slowly. Hunger and thirst rise at half rate while asleep."""
    level, name, led, thought = L_SLEEP, "SLEEP", 0x300060, "zzz... zzz..."

    def wants(self, s):
        return s.tired_need

    def act(self, s):                                 # stop command: motors stay at 0
        s.sleeping = True
        k = 0.5 + 0.5 * math.sin(s.t * 1.5)
        self.led = (int(40 + 120 * k) << 16) | int(80 + 175 * k)
        return 0.0, 0.0


# ======================= HIGH-PRIORITY LEVEL (chosen) =======================
class PatrolCheckpoints(Layer):
    """L5 Patrol checkpoints (daily job) - trigger: free (day, no needs), not on a break.
    Starts after 15 s of wandering. Visits the 3 traffic cones in order (path integration); at each it
    faces the cone and 'scans' it (blinking orange LEDs, 1.5 s). A full round earns a
    40 s break; an unreachable cone is skipped after 25 s. Own obstacle reflex + detour."""
    level, name, led = L_PATROL, "PATROL CHECKPOINTS", 0xFF8000

    def __init__(self):
        self.index, self.phase, self.until, self.leg_start, self.scanned = 0, "go", 0.0, None, 0
        self.break_until, self.last_act_t, self.detour_until, self.reflex = 15.0, -100.0, 0.0, TurnAway()

    def wants(self, s):
        if not free(s) or s.t < self.break_until:
            return False
        return not (self.phase == "go" and s.path_blocked and s.t - self.last_act_t > 0.5)

    def next_checkpoint(self, s):
        self.index = (self.index + 1) % len(CHECKPOINTS)
        self.phase, self.leg_start = "go", s.t
        if self.index == 0:                           # full round done: take a break
            self.break_until = s.t + 40.0

    def act(self, s):
        if s.t - self.last_act_t > 5.0 or self.leg_start is None:
            self.leg_start = s.t                      # (re)starting this leg
        self.last_act_t = s.t
        post, stand = CHECKPOINTS[self.index]
        n, dist = self.index + 1, math.hypot(stand[0] - s.x, stand[1] - s.y)
        if self.phase == "go":
            self.led, self.thought = 0xFF8000, "on patrol... heading to checkpoint %d" % n
            if s.t - self.leg_start > 25.0:
                self.next_checkpoint(s)               # cannot reach it: skip
                return 0.0, 0.0
            if dist < 0.06:
                self.phase = "face"
            self.reflex.update(s)
            if s.obstacle and dist > 0.1:
                self.detour_until = s.t + 0.7         # turn away, then drive past it
                return self.reflex.act(s, 0.45)
            if s.t < self.detour_until:
                return 0.45 * MAX_SPEED, 0.45 * MAX_SPEED
            return go_towards(s, stand[0], stand[1], 0.5)
        if self.phase == "face":
            err = (math.atan2(post[1] - s.y, post[0] - s.x) - s.heading + math.pi) % (2 * math.pi) - math.pi
            if abs(err) < 0.12:
                self.phase, self.until = "scan", s.t + 1.5
            sp = clamp(err * 4.0, -0.3, 0.3) * MAX_SPEED
            return -sp, sp
        self.thought = "checkpoint %d... scanning... all clear!" % n
        self.led = 0xFF8000 if int(s.t * 6) % 2 else 0
        if s.t >= self.until:
            self.scanned += 1
            self.next_checkpoint(s)
        return 0.0, 0.0


class CuriosityPhoto(Layer):
    """L6 Curiosity photographer - trigger: free AND a purple duck or the pink ball is
    in view AND that kind of object has not been photographed for 90 s. LATCHED phases:
    APPROACH until it looks big -> FRAME it in the centre -> SHOOT: stop, white LED
    'flash', save the camera image as a photo. Animals explore novel objects; the photos
    are the proof. Curiosity interrupts the patrol job (L5), but not needs or danger."""
    level, name, led = L_PHOTO, "CURIOSITY PHOTOGRAPHER", 0xA0A0FF
    CLOSE_SIZE = {MAGENTA: 26, PURPLE: 28}           # blob size (pixels) when close enough

    def __init__(self, camera, photo_dir):
        self.camera, self.photo_dir, self.phase, self.target = camera, photo_dir, None, None
        self.phase_end = self.session_end = self.cooldown_until = 0.0
        self.last_shot, self.last_act_t, self.count = {MAGENTA: -1e3, PURPLE: -1e3}, -1.0, 0

    def stop(self, s, cooldown):
        self.phase, self.target, self.cooldown_until = None, None, s.t + cooldown

    def wants(self, s):
        if self.phase is not None:                    # latched until the photo is taken
            if not free(s) or s.t > self.session_end or s.t - self.last_act_t > 0.5:
                self.stop(s, 10.0)                    # interrupted or too slow: give up
            return self.phase is not None
        if not free(s) or s.t < self.cooldown_until or s.path_blocked:
            return False
        for c in (PURPLE, MAGENTA):
            if s.photo_seen[c] and s.t - self.last_shot[c] > 90.0:
                self.target, self.phase, self.session_end = c, "approach", s.t + 25.0
                return True
        return False

    def act(self, s):
        self.last_act_t, c = s.t, self.target
        seen, cx, size = s.photo_seen[c], s.photo_cx[c], s.photo_size[c]
        if self.phase == "approach":
            self.led, self.thought = 0xA0A0FF, "ooh, what's that %s?" % PHOTO_NAMES[c]
            if seen and (size >= self.CLOSE_SIZE[c] or s.ir_front > IR_OFF):
                self.phase, self.phase_end = "frame", s.t + 1.5
            elif seen:
                return steer_to(cx, 0.45 * MAX_SPEED)
            else:
                return 0.25 * MAX_SPEED, -0.25 * MAX_SPEED       # look around for it
        if self.phase == "frame":
            self.thought = "hold still... framing the shot"
            if (seen and abs(cx) < 0.12) or s.t >= self.phase_end:
                self.phase, self.phase_end = "shoot", s.t + 1.2
            else:
                sp = (0.12 if seen else 0.15) * MAX_SPEED * (1 if (not seen or cx > 0) else -1)
                return sp, -sp
        self.thought = "say cheese!  *CLICK*"
        self.led = 0xFFFFFF if 0.6 < self.phase_end - s.t < 0.9 else 0x101010
        if self.phase_end - s.t < 0.6 and self.last_shot[c] < self.phase_end - 2.0:
            self.count += 1
            try:
                os.makedirs(self.photo_dir, exist_ok=True)
                self.camera.saveImage(os.path.join(self.photo_dir, "photo_%02d_%s.png"
                                                   % (self.count, PHOTO_NAMES[c])), 100)
            except OSError:
                pass
            self.last_shot[c] = s.t
            print("[%6.1f s]    photo %d saved (%s)" % (s.t, self.count, PHOTO_NAMES[c]))
        if s.t >= self.phase_end:
            self.stop(s, 15.0)
        return 0.0, 0.0


class HomeAtNight(Layer):
    """L7 Nocturnal homing - trigger: dark for 3 s (upward light sensors). Goes home by
    path integration; near the nest the night-lamp (left/right light sensors) and the
    glowing yellow bed (camera) guide it. On the bed (floor camera yellow) it waits and,
    once tired, releases control so L3 Sleep takes over - it always sleeps in its nest.
    Own obstacle reflex, otherwise Sleep (below) could capture control at an obstacle."""
    level, name, led = L_HOME, "NOCTURNAL HOMING", 0xFFB040

    def __init__(self):
        self.reflex, self.search, self.detour_until = TurnAway(), SearchPattern(), 0.0
        self.settle_until = self.off_bed_since = self.near_since = None

    def wants(self, s):
        if not s.dark:
            s.at_home, self.settle_until = False, None
            return False
        if self.settle_until is not None:
            if s.t < self.settle_until:
                return True                           # latched: drive fully onto the bed
            s.at_home, self.settle_until = True, None
        if s.at_home and s.floor_colour != YELLOW:
            self.off_bed_since = self.off_bed_since or s.t
            if s.t - self.off_bed_since > 1.5:
                s.at_home = False                     # chased off the bed (e.g. by Flee)
        else:
            self.off_bed_since = None
        return not s.at_home or not s.tired_need     # on the bed: wait until sleepy

    def act(self, s):
        if s.at_home:
            self.thought = "home sweet home... so sleepy..."
            return 0.0, 0.0
        if self.settle_until is None and s.floor_colour == YELLOW:
            self.settle_until = s.t + 0.8             # bed found: move onto its middle
        if self.settle_until is not None:
            self.thought = "my cosy bed!"
            return 0.3 * MAX_SPEED, 0.3 * MAX_SPEED
        self.thought = "it's getting dark... time to go home"
        self.reflex.update(s)
        if s.obstacle or (self.reflex.direction is not None and s.ir_front > IR_OFF):
            self.detour_until = s.t + 0.7
            return self.reflex.act(s, 0.45)
        if s.t < self.detour_until:
            return 0.45 * MAX_SPEED, 0.45 * MAX_SPEED
        total = s.light_left + s.light_right
        if total > 150:                               # near the night-lamp: follow its light
            return steer_to(clamp((s.light_right - s.light_left) / total * 3.0, -1, 1), 0.45 * MAX_SPEED)
        if s.bed_seen and math.hypot(HOME[0] - s.x, HOME[1] - s.y) < 0.45:
            return steer_to(s.bed_cx, 0.45 * MAX_SPEED)        # the glowing bed is in sight
        if math.hypot(HOME[0] - s.x, HOME[1] - s.y) < 0.08:    # home by estimate, no bed: search
            if self.near_since is None:
                self.near_since = s.t
                self.search.reset(s)
            return self.search.act(s)
        self.near_since = None
        return go_towards(s, HOME[0], HOME[1], 0.55)


class Dizzy(Layer):
    """L8 Dizzy (funny after-effect) - trigger: a flee (L9) has just ended, at most once
    every 30 s. LATCHED 4 s: wobbles forward in zig-zags with rainbow LEDs. Being
    disoriented overrides everything below; if the cat returns, Flee takes over again."""
    level, name, smooth, thought = L_DIZZY, "DIZZY", False, "whoa... the room is spinning..."

    def __init__(self, flee):
        self.flee, self.until, self.handled, self.cooldown_until, self.count = flee, -1.0, -1.0, 0.0, 0

    def wants(self, s):
        if s.t < self.until:
            return True
        end = self.flee.until                         # when the last flee ended
        if self.flee.count and end != self.handled and end <= s.t < end + 1.0:
            self.handled = end
            if s.t >= self.cooldown_until:
                self.until, self.cooldown_until = s.t + 4.0, s.t + 30.0
                self.count += 1
                return True
        return False

    def act(self, s):
        self.led = hsv_to_int(s.t * 400.0)
        if s.ir_front > IR_OFF:                       # even dizzy, it does not hit walls
            return -0.25 * MAX_SPEED, 0.25 * MAX_SPEED
        wob = 0.9 * math.sin(s.t * 7.0)               # wobbly zig-zag walk
        return 0.3 * MAX_SPEED * (1 + wob), 0.3 * MAX_SPEED * (1 - wob)


class Flee(Layer):
    """L9 Flee predator (survival, top priority) - trigger: the cat is close (big red
    blob). LATCHED until 2.5 s after the cat is out of view. "EEK!" jump back (0.25 s),
    spin away from the cat, then a zig-zag run (swerve every 0.45 s) bending away from
    walls. Interrupts everything, even sleep. Habituation: 4 s after a flee the cat is
    ignored unless very close; one flee lasts at most 10 s, then 6 s of ignoring."""
    level, name, smooth = L_FLEE, "FLEE PREDATOR!", False

    def __init__(self):
        self.until, self.away, self.led, self.count = -1.0, 1, 0xFF0000, 0
        self.started, self.ignore_until, self.reflex = 0.0, 0.0, TurnAway()

    def wants(self, s):
        if s.t < self.ignore_until:
            return False
        if s.cat_seen and (s.t < self.until or s.t >= self.until + 4.0 or s.cat_size >= 320):
            if s.t >= self.until:
                self.count, self.started = self.count + 1, s.t
            elif s.t - self.started > 10.0:           # fled too long: give up for 6 s
                self.until, self.ignore_until = s.t, s.t + 6.0
                return False
            self.until, self.away = s.t + 2.5, (1 if s.cat_cx <= 0 else -1)
        return s.t < self.until

    def act(self, s):
        self.led = 0xFF0000 if int(s.t * 8) % 2 else 0x200000
        k = s.t - self.started
        if k < 0.25:
            self.thought = "EEK!"
            return -MAX_SPEED, -MAX_SPEED
        if s.cat_seen:                                # spin away from the cat
            self.thought = "AAAAH!  CAT!  RUN!"
            return (MAX_SPEED, -0.3 * MAX_SPEED) if self.away == 1 else (-0.3 * MAX_SPEED, MAX_SPEED)
        self.thought = "zig! zag! can't catch me!"
        self.reflex.update(s)
        if s.ir_front > IR_OFF:
            return self.reflex.act(s, 0.8)
        bias = clamp((s.ir_left - s.ir_right) / 150.0, -0.5, 0.5) + (0.45 if int(k / 0.45) % 2 else -0.45)
        return MAX_SPEED * (1 - max(0.0, -bias)), MAX_SPEED * (1 - max(0.0, bias))


# ======================= ENVIRONMENT ANIMATION (not behaviour) =======================
class CatAnimator:
    """Moves the red cat: NAP (25-40 s) -> HUNT (stalks the critter up to 15 s, slower
    than the critter, loses interest if it stays still) -> PATROL to the next nap spot.
    Steers around obstacles and walls and never shoves the critter."""
    ROUTE = [(0.45, -0.38), (0.45, 0.10), (0.25, 0.15), (-0.10, 0.08),
             (-0.20, -0.08), (-0.10, -0.45), (0.25, -0.62)]
    NAP_AT = (0, 3)
    OBSTACLES = [(0.0, -0.15), (-0.38, -0.25), (0.15, 0.40), (-0.70, -0.70), (-0.70, -0.42), (-0.56, -0.56),
                 (0.05, 0.67), (0.62, 0.50), (0.67, -0.45), (-0.45, 0.45), (0.66, 0.06)]

    def __init__(self, sup, critter):
        node = sup.getFromDef("CAT")
        self.trans, self.rot, self.critter = node.getField("translation"), node.getField("rotation"), critter
        self.pos, self.heading, self.target = list(self.ROUTE[0]), math.pi / 2, 1
        self.mood, self.mood_until, self.still_ref, self.still_since = "nap", 25.0, None, 0.0

    def steer(self, goal, dt, speed):
        gx, gy = goal[0] - self.pos[0], goal[1] - self.pos[1]
        d = math.hypot(gx, gy) or 1e-6
        vx, vy = gx / d, gy / d
        for ox, oy in self.OBSTACLES:                 # pushed away from nearby obstacles
            rx, ry = self.pos[0] - ox, self.pos[1] - oy
            r = math.hypot(rx, ry)
            if r < 0.17:
                vx, vy = vx + (0.17 - r) / 0.17 * 2.5 * rx / r, vy + (0.17 - r) / 0.17 * 2.5 * ry / r
        vx -= max(0.0, abs(self.pos[0]) - 0.6) / 0.04 * math.copysign(1, self.pos[0])   # and walls
        vy -= max(0.0, abs(self.pos[1]) - 0.6) / 0.04 * math.copysign(1, self.pos[1])
        err = (math.atan2(vy, vx) - self.heading + math.pi) % (2 * math.pi) - math.pi
        self.heading += clamp(err, -2.5 * dt, 2.5 * dt)
        if abs(err) < 0.5:
            step = min(speed * dt, d)
            self.pos = [clamp(self.pos[0] + step * math.cos(self.heading), -0.68, 0.68),
                        clamp(self.pos[1] + step * math.sin(self.heading), -0.68, 0.68)]
        return d

    def step(self, t, dt):
        cp = self.critter.getPosition()
        rx, ry = cp[0] - self.pos[0], cp[1] - self.pos[1]
        dist = math.hypot(rx, ry)
        if self.mood == "nap":
            if t >= self.mood_until:
                self.mood, self.mood_until, self.still_ref = "hunt", t + 15.0, None
            return
        if self.mood == "hunt":
            if self.still_ref is None or math.hypot(cp[0] - self.still_ref[0], cp[1] - self.still_ref[1]) > 0.01:
                self.still_ref, self.still_since = (cp[0], cp[1]), t
            if (dist < 0.4 and t - self.still_since > 2.5) or t >= self.mood_until or dist > 1.0:
                self.mood = "patrol"
                return
            if dist > 0.14:
                self.steer(cp, dt, 0.065)
        else:
            ahead = abs((math.atan2(ry, rx) - self.heading + math.pi) % (2 * math.pi) - math.pi) < 1.1
            if ahead and dist < 0.16:
                return                                # wait: never shove the critter
            if self.steer(self.ROUTE[self.target], dt, 0.05) < 0.03:
                if self.target in self.NAP_AT:
                    self.mood, self.mood_until = "nap", t + random.uniform(25.0, 40.0)
                self.target = (self.target + 1) % len(self.ROUTE)
        self.trans.setSFVec3f([self.pos[0], self.pos[1], 0.0])
        self.rot.setSFRotation([0, 0, 1, self.heading])


class DayNight:
    """Fades sky and sun down at NIGHT_START, switches on the small night-lamp, and
    brings the day back after NIGHT_LENGTH seconds."""
    def __init__(self, sup):
        f = lambda d, n: sup.getFromDef(d).getField(n)
        self.sun, self.sky, self.skylight = f("SUN", "intensity"), f("SKY", "luminosity"), f("SKYLIGHT", "luminosity")
        self.lamp, self.bulb, self.last_k = f("LAMP", "intensity"), f("BULB", "emissiveColor"), -1.0

    def step(self, t):
        k = min(1.0, max(0.0, (t - NIGHT_START) / NIGHT_FADE))
        k = min(k, max(0.0, 1.0 - (t - NIGHT_START - NIGHT_LENGTH) / NIGHT_FADE))
        if abs(k - self.last_k) < 0.01:
            return
        self.last_k = k                               # sun, sky and sky-light dim; lamp glows
        for field, value in ((self.sun, 1.2 * (1 - k)), (self.sky, 1.0 - 0.8 * k),
                             (self.skylight, 1.0 - 0.88 * k), (self.lamp, LAMP_INTENSITY * k)):
            field.setSFFloat(value)
        self.bulb.setSFColor([1.0 * k, 0.82 * k, 0.55 * k])


# ======================= MAIN CONTROLLER =======================
class Critter:
    def __init__(self):
        random.seed(SEED)
        sup = self.sup = Supervisor()
        self.ts = int(sup.getBasicTimeStep())
        dev = sup.getDevice
        self.lm, self.rm = dev("left wheel motor"), dev("right wheel motor")
        for m in (self.lm, self.rm):
            m.setPosition(float("inf"))
        self.ps = [dev("ps%d" % i) for i in range(8)]                      # IR proximity
        self.cam, self.floor_cam, self.compass = dev("camera"), dev("floor_cam"), dev("compass")
        self.enc = [dev("left wheel sensor"), dev("right wheel sensor")]   # wheel encoders
        self.light = [dev("light_left"), dev("light_right"), dev("sky_red"), dev("sky_blue")]
        for d in self.ps + self.enc + self.light + [self.cam, self.floor_cam, self.compass]:
            d.enable(self.ts)
        self.leds = [dev("led%d" % i) for i in (1, 3, 5, 7)]                # RGB LEDs (v2)
        s = self.s = State()
        s.t, s.dt = 0.0, self.ts / 1000.0
        s.hunger, s.thirst, s.tired = HUNGER_START, THIRST_START, TIRED_START
        s.hunger_need = s.thirst_need = s.tired_need = False
        s.at_home = s.dark = s.sleeping = s.obstacle = False
        s.floor_colour, s.clear_at, s.path_blocked = NONE, -1.0, False
        s.x, s.y, s.heading = START_POSE
        self.enc_prev, self.ir, self.dark_since, self.ml, self.mr = None, [68.0] * 8, None, 0.0, 0.0
        self.deb = {c: Debounce() for c in (GREEN, BLUE, YELLOW, MAGENTA, PURPLE)}
        self.deb[RED] = Debounce(2, 4)
        self.floor_deb = {c: Debounce() for c in (GREEN, BLUE, YELLOW)}
        here = os.path.dirname(os.path.abspath(__file__))
        self.avoid, self.patrol, self.flee = Avoid(), PatrolCheckpoints(), Flee()
        self.photo, self.dizzy = CuriosityPhoto(self.cam, os.path.join(here, "photos")), Dizzy(self.flee)
        self.layers = [Wander(), SearchFoodEat(), SearchWaterDrink(), Sleep(), self.avoid,
                       self.patrol, self.photo, HomeAtNight(), self.dizzy, self.flee]
        self.active, self.done = None, set()          # done = layers active at least once
        self.me, self.daynight = sup.getSelf(), DayNight(sup)
        self.cat = CatAnimator(sup, self.me)
        self.log = None
        if TEST_MODE:                                 # automatic testing only
            logdir = os.environ.get("CRITTER_LOGDIR", os.path.join(here, "..", "..", "logs"))
            os.makedirs(logdir, exist_ok=True)
            self.log = open(os.path.join(logdir, "run_seed%d.csv" % SEED), "w")
            self.log.write("t,layer,name,hunger,thirst,tired,x,y,est_x,est_y,checkpoints,photos,dizzy\n")

    def odometry(self):
        """Path integration: compass gives the heading, wheel encoders the distance."""
        s = self.s
        l, r = self.enc[0].getValue(), self.enc[1].getValue()
        if self.enc_prev is not None:
            dc = ((l - self.enc_prev[0]) + (r - self.enc_prev[1])) / 2.0 * WHEEL_RADIUS
            v = self.compass.getValues()
            s.heading = math.atan2(v[0], v[1])
            if dc > 0 and s.ir_front > 250:
                dc = 0.0                              # pressed against something: wheels slip
            s.x = clamp(s.x + dc * math.cos(s.heading), -0.72, 0.72)   # never outside the arena
            s.y = clamp(s.y + dc * math.sin(s.heading), -0.72, 0.72)
            if s.floor_colour == YELLOW and math.hypot(s.x - HOME[0], s.y - HOME[1]) > 0.09:
                d = math.hypot(s.x - HOME[0], s.y - HOME[1])            # on the bed: re-calibrate
                s.x, s.y = HOME[0] + (s.x - HOME[0]) / d * 0.09, HOME[1] + (s.y - HOME[1]) / d * 0.09
        self.enc_prev = (l, r)

    def sense(self):
        s = self.s
        self.ir = [0.5 * a + 0.5 * p.getValue() for a, p in zip(self.ir, self.ps)]   # smoothed IR
        ir = self.ir
        s.ir_front = max(ir[0], ir[1], ir[6], ir[7])
        s.ir_left, s.ir_right = ir[7] + ir[6] + 0.5 * ir[5], ir[0] + ir[1] + 0.5 * ir[2]
        was, s.obstacle = s.obstacle, s.ir_front > (IR_OFF if s.obstacle else IR_ON)  # hysteresis
        s.clear_at = max(s.clear_at, s.t + (0.25 if was else 0.6)) if s.obstacle else s.clear_at
        s.path_blocked = s.obstacle or s.t < s.clear_at   # own IR timer: moving layers give way
        s.light_left, s.light_right = self.light[0].getValue(), self.light[1].getValue()
        red, blue = self.light[2].getValue(), self.light[3].getValue()
        ratio = blue / red if red > 1e-3 else 1.0
        raw = not (red > DAY_RED and ratio > DAY_RATIO) if s.dark else (red < DARK_RED or ratio < DARK_RATIO)
        if raw == s.dark:
            self.dark_since = None
        elif self.dark_since is None:
            self.dark_since = s.t
        elif s.t - self.dark_since > 3.0:             # must last 3 s (a shadow is not night)
            s.dark, self.dark_since = raw, None
        # front camera: count each colour and its mean x position (-1 left .. +1 right)
        img, w, h = self.cam.getImage(), self.cam.getWidth(), self.cam.getHeight()
        cnt, sx = [0] * 8, [0.0] * 8
        horizon, sky = h * 20 // 39, h * 8 // 39
        for y in range(sky, h):
            for x in range(w):
                i = 4 * (y * w + x)
                c = classify(img[i + 2], img[i + 1], img[i])
                if c == NONE or (c in (GREEN, BLUE, YELLOW) and y < horizon) or \
                        (c in (MAGENTA, PURPLE) and y < h * 15 // 39):
                    continue                          # floor colours / small objects: no sky
                cnt[c] += 1
                sx[c] += x
        cx = lambda c: (sx[c] / cnt[c] / ((w - 1) / 2.0) - 1.0) if cnt[c] else 0.0
        s.floor_seen = {c: self.deb[c].update(cnt[c] >= 6) for c in (GREEN, BLUE)}
        s.floor_cx = {GREEN: cx(GREEN), BLUE: cx(BLUE)}
        s.bed_seen, s.bed_cx = self.deb[YELLOW].update(cnt[YELLOW] >= 6), cx(YELLOW)
        s.cat_seen, s.cat_cx, s.cat_size = self.deb[RED].update(cnt[RED] >= 140), cx(RED), cnt[RED]
        s.photo_seen = {c: self.deb[c].update(cnt[c] >= 4) for c in (MAGENTA, PURPLE)}
        s.photo_cx = {c: cx(c) for c in (MAGENTA, PURPLE)}
        s.photo_size = {c: cnt[c] for c in (MAGENTA, PURPLE)}
        # floor camera: what is under the critter?
        fimg, n = self.floor_cam.getImage(), self.floor_cam.getWidth() * self.floor_cam.getHeight()
        fc = [0] * 8
        for i in range(0, 4 * n, 4):
            fc[classify(fimg[i + 2], fimg[i + 1], fimg[i])] += 1
        s.floor_colour = NONE
        for c in (GREEN, BLUE, YELLOW):
            if self.floor_deb[c].update(fc[c] > 0.6 * n):
                s.floor_colour = c

    def update_drives(self):
        s, dt = self.s, self.s.dt
        half = 0.5 if s.sleeping else 1.0
        s.hunger = max(0.0, s.hunger - EAT_RATE * dt) if s.consuming == "hunger" else \
            min(100.0, s.hunger + HUNGER_RATE * dt * half)
        s.thirst = max(0.0, s.thirst - DRINK_RATE * dt) if s.consuming == "thirst" else \
            min(100.0, s.thirst + THIRST_RATE * dt * half)
        s.tired = max(0.0, s.tired - REST_RATE * dt) if s.sleeping else \
            min(100.0, s.tired + (TIRED_RATE_DARK if s.dark else TIRED_RATE) * dt)
        for d, trig in (("hunger", HUNGER_TRIGGER), ("thirst", THIRST_TRIGGER), ("tired", TIRED_TRIGGER)):
            v, need = getattr(s, d), getattr(s, d + "_need")
            if need != (v >= trig if not need else v > 0.0):          # ON at trigger, OFF at 0
                setattr(s, d + "_need", not need)

    def arbitrate(self):
        """Subsumption: ask L9 first ... L0 last; the first layer that wants control wins."""
        s = self.s
        return next(layer for layer in reversed(self.layers) if layer.wants(s))

    def label(self, layer):
        """On-screen display (large, bright): active layer, layers completed, thought, drives."""
        s, put = self.s, self.sup.setLabel
        level = "HIGH" if layer.level >= L_PATROL else "LOW"
        done = " ".join(("L%d" % i) if i in self.done else "--" for i in range(10))
        put(0, "%5.1fs  ACTIVE: L%d %s (%s)" % (s.t, layer.level, layer.name, level), 0.01, 0.765, 0.085,
            0xFFFF00 if level == "HIGH" else 0xFFFFFF, 0.0, "Arial Black")
        put(1, "LAYERS COMPLETED %d/10:  %s" % (len(self.done), done), 0.01, 0.825, 0.07, 0x00FF66, 0.0,
            "Arial Black")
        put(2, '"%s"' % layer.thought, 0.01, 0.875, 0.075, 0x00FFFF, 0.0, "Arial Black")
        put(3, "hunger %3d  thirst %3d  tired %3d  |  checkpoints %d  photos %d  |  %s" % (
            s.hunger, s.thirst, s.tired, self.patrol.scanned, self.photo.count, "NIGHT" if s.dark else "DAY"),
            0.01, 0.93, 0.065, 0xFFFFFF, 0.0, "Arial Black")

    def run(self):
        s = self.s
        while self.sup.step(self.ts) != -1:
            s.t, s.consuming, s.sleeping = self.sup.getTime(), None, False
            self.cat.step(s.t, s.dt)                  # environment (not behaviour)
            self.daynight.step(s.t)
            self.sense()
            self.odometry()
            layer = self.arbitrate()                  # highest wanting layer wins
            if layer is not self.active:              # console: report every change of layer
                new = layer.level not in self.done
                self.done.add(layer.level)
                print("[%6.1f s] L%d %-24s%s" % (s.t, layer.level, layer.name,
                      "   <-- NEW! layers completed %d/10" % len(self.done) if new else ""))
            left, right = layer.act(s)
            self.avoid.end_episode_if_idle(s, layer is self.avoid)
            self.update_drives()
            if layer.smooth:                          # smooth motor changes (no jerks)
                left = self.ml + clamp(left - self.ml, -1.5, 1.5)
                right = self.mr + clamp(right - self.mr, -1.5, 1.5)
            self.ml, self.mr = clamp(left), clamp(right)
            self.lm.setVelocity(self.ml)
            self.rm.setVelocity(self.mr)
            [led.set(layer.led) for led in self.leds]
            self.label(layer)
            if self.log:
                self.write_log(layer)
            self.active = layer

    def write_log(self, layer):
        """Automatic testing only: CSV log every 0.5 s and on every layer change."""
        s, p = self.s, self.me.getPosition()
        if layer is not self.active or int(s.t / 0.5) != int((s.t - s.dt) / 0.5):
            self.log.write("%.3f,%d,%s,%.1f,%.1f,%.1f,%.3f,%.3f,%.3f,%.3f,%d,%d,%d\n" % (
                s.t, layer.level, layer.name, s.hunger, s.thirst, s.tired, p[0], p[1], s.x, s.y,
                self.patrol.scanned, self.photo.count, self.dizzy.count))
        if s.t >= float(os.environ.get("CRITTER_SECONDS", "570")):
            self.log.close()
            self.log = self.sup.simulationQuit(0)


if __name__ == "__main__":
    Critter().run()
