import time
import math
from sim_info import info

# ─────────────────────────────────────────────
#  CONFIG
# ─────────────────────────────────────────────
UPDATE_HZ        = 20
DRIFT_ANGLE_MIN  = 5.0
DRIFT_SPEED_MIN  = 30.0
SCORE_INTERVAL   = 0.1
LOG_FILE         = "drift_log.csv"

# ─────────────────────────────────────────────
#  HELPERS
# ─────────────────────────────────────────────
def clean(value, threshold=0.5):
    return 0.0 if abs(value) < threshold else float(value)

def calc_drift_angle(vx, vz, heading):
    """
    AC gives world-space velocity[0,1,2] = X, Y, Z.
    Rotate into car-local frame using heading (yaw, radians).
    Slip angle = atan2(|lateral|, |longitudinal|).
    """
    cos_h  = math.cos(-heading)
    sin_h  = math.sin(-heading)
    local_x =  vx * cos_h + vz * sin_h   # lateral
    local_z = -vx * sin_h + vz * cos_h   # longitudinal
    if abs(local_z) < 0.3:
        return 0.0
    return math.degrees(math.atan2(abs(local_x), abs(local_z)))


# ─────────────────────────────────────────────
#  DRIFT SESSION STATE
# ─────────────────────────────────────────────
class DriftSession:
    def __init__(self):
        self.reset_run()
        self.best_angle    = 0.0
        self.best_speed    = 0.0
        self.best_score    = 0.0
        self.best_duration = 0.0
        self.total_drifts  = 0
        self.total_time    = 0.0
        self.session_score = 0.0

    def reset_run(self):
        self.in_drift         = False
        self.drift_start      = 0.0
        self.drift_duration   = 0.0
        self.peak_angle       = 0.0
        self.peak_speed       = 0.0
        self.peak_lat_g       = 0.0
        self.score_accum      = 0.0
        self.sustained_over20 = 0.0

    def start_drift(self, ts):
        self.in_drift    = True
        self.drift_start = ts

    def update_drift(self, angle, speed, lat_g, ts, steer_deg):
        self.drift_duration   = ts - self.drift_start
        self.peak_angle       = max(self.peak_angle, angle)
        self.peak_speed       = max(self.peak_speed, speed)
        self.peak_lat_g       = max(self.peak_lat_g, lat_g)
        if angle > 20:
            self.sustained_over20 += 1.0 / UPDATE_HZ
        counter_bonus = 1.2 if abs(steer_deg) > 10 else 1.0
        tick_score = (
            (angle  / 45.0)  * 50
            + (speed / 100.0) * 30
            + lat_g           * 10
        ) * counter_bonus / UPDATE_HZ
        self.score_accum += tick_score

    def end_drift(self):
        dur = self.drift_duration
        if dur > 0.3:
            sustain_mult = 1.0 + min(self.sustained_over20 / 5.0, 1.0)
            final_score  = self.score_accum * sustain_mult
            self.total_drifts  += 1
            self.total_time    += dur
            self.session_score += final_score
            if self.peak_angle  > self.best_angle:    self.best_angle    = self.peak_angle
            if self.peak_speed  > self.best_speed:    self.best_speed    = self.peak_speed
            if final_score      > self.best_score:    self.best_score    = final_score
            if dur              > self.best_duration: self.best_duration = dur
            return {
                "duration"  : round(dur, 2),
                "peak_angle": round(self.peak_angle, 1),
                "peak_speed": round(self.peak_speed, 1),
                "peak_lat_g": round(self.peak_lat_g, 2),
                "score"     : round(final_score, 1),
                "sustained" : round(self.sustained_over20, 2),
            }
        self.reset_run()
        return None

    def drift_tips(self, angle, speed, steer_deg, throttle, gear):
        tips = []
        if angle < 10 and speed > 40:
            tips.append("Initiate more – lift throttle or flick to start rotation")
        if angle > 50:
            tips.append("Monster angle! Counter-steer harder to avoid spin")
        if abs(steer_deg) < 5 and angle > 15:
            tips.append("Add counter-steer to hold your angle")
        if throttle < 0.3 and angle > 20:
            tips.append("Feed more throttle to keep the rear out")
        if gear > 3 and speed < 60:
            tips.append("Drop a gear – need more torque at this speed")
        if speed < DRIFT_SPEED_MIN and angle > DRIFT_ANGLE_MIN:
            tips.append("Pick up speed – slow drifts bleed points fast")
        return tips


session = DriftSession()

# ─────────────────────────────────────────────
#  CSV LOG
# ─────────────────────────────────────────────
with open(LOG_FILE, "w") as f:
    f.write("timestamp,speed_kmh,rpm,throttle,brake,gear,"
            "drift_angle_deg,steer_angle_deg,lat_g,lon_g,"
            "rear_slip,front_slip,rear_tyre_temp_c,in_drift,run_score\n")

# ─────────────────────────────────────────────
#  MAIN LOOP
# ─────────────────────────────────────────────
print("=" * 70)
print("  ASSETTO CORSA – DRIFT TELEMETRY v2   (Ctrl+C to stop)")
print("=" * 70)

last_display  = 0.0
last_tip_tick = -1
SLEEP = 1.0 / UPDATE_HZ

try:
    while True:
        p  = info.physics
        ts = time.time()

        # ── Correct attribute names from SPageFilePhysics ─────────────────
        speed     = clean(p.speedKmh, 0.3)
        rpm       = p.rpms
        throttle  = p.gas
        brake     = p.brake
        gear      = p.gear          # 0=R, 1=N, 2=1st …
        heading   = p.heading       # car yaw, radians (world)

        # steerAngle is in radians
        steer_rad = p.steerAngle
        steer_deg = math.degrees(steer_rad)

        # velocity = world-space [x, y, z] in m/s
        vel   = p.velocity
        vel_x = vel[0]
        vel_z = vel[2]

        # accG = local-space G-forces [x=lateral, y=vertical, z=longitudinal]
        accg  = p.accG
        lat_g = abs(accg[0])
        lon_g = accg[2]

        # wheelSlip [FL, FR, RL, RR]
        ws         = p.wheelSlip
        rear_slip  = (abs(ws[2]) + abs(ws[3])) / 2.0
        front_slip = (abs(ws[0]) + abs(ws[1])) / 2.0

        # tyreCoreTemperature [FL, FR, RL, RR] in °C
        tt        = p.tyreCoreTemperature
        rear_temp = (tt[2] + tt[3]) / 2.0

        # ── Drift angle ────────────────────────────────────────────────────
        drift_angle = calc_drift_angle(vel_x, vel_z, heading)

        # ── Drift detection ────────────────────────────────────────────────
        is_drifting = drift_angle >= DRIFT_ANGLE_MIN and speed >= DRIFT_SPEED_MIN

        if is_drifting and not session.in_drift:
            session.reset_run()
            session.start_drift(ts)

        if session.in_drift:
            session.update_drift(drift_angle, speed, lat_g, ts, steer_deg)

        if not is_drifting and session.in_drift:
            result = session.end_drift()
            session.in_drift = False
            if result:
                print("\n" + "─" * 70)
                print(f"  DRIFT COMPLETE!")
                print(f"     Duration      : {result['duration']}s")
                print(f"     Peak angle    : {result['peak_angle']}deg")
                print(f"     Peak speed    : {result['peak_speed']} km/h")
                print(f"     Peak lat G    : {result['peak_lat_g']}G")
                print(f"     >20deg time   : {result['sustained']}s")
                print(f"     SCORE         : {result['score']:.1f} pts")
                print(f"  ** Session best : {session.best_score:.1f} pts  |  "
                      f"Best angle: {session.best_angle:.1f}deg  |  "
                      f"Best dur: {session.best_duration:.1f}s")
                print("─" * 70)
            session.reset_run()

        # ── Live display ───────────────────────────────────────────────────
        if ts - last_display >= SCORE_INTERVAL:
            last_display = ts
            gear_str = ["R","N","1","2","3","4","5","6","7"][min(gear, 8)]
            status   = "[DRIFTING]" if is_drifting else "[ cruise ]"
            score_str = f" pts:{session.score_accum:.0f}" if is_drifting else ""
            print(
                f"\r{status}  "
                f"Spd:{speed:5.1f}  "
                f"RPM:{rpm:5.0f}  "
                f"G:{gear_str}  "
                f"Drift:{drift_angle:5.1f}deg  "
                f"Steer:{steer_deg:+6.1f}deg  "
                f"Thr:{throttle:.2f}  "
                f"Brk:{brake:.2f}  "
                f"LatG:{lat_g:.2f}  "
                f"RSlip:{rear_slip:4.1f}  "
                f"Tire:{rear_temp:.0f}C"
                + score_str,
                end="", flush=True
            )

        # ── Tips while drifting (every ~2s) ───────────────────────────────
        if is_drifting and session.drift_duration > 0.5:
            tick = int(session.drift_duration * (UPDATE_HZ / 40))
            if tick != last_tip_tick:
                last_tip_tick = tick
                tips = session.drift_tips(drift_angle, speed, steer_deg, throttle, gear)
                if tips:
                    print(f"\n  TIP: {tips[0]}", flush=True)

        # ── CSV ────────────────────────────────────────────────────────────
        with open(LOG_FILE, "a") as f:
            f.write(
                f"{ts:.3f},{speed:.2f},{rpm:.0f},{throttle:.3f},{brake:.3f},{gear},"
                f"{drift_angle:.2f},{steer_deg:.2f},{lat_g:.3f},{lon_g:.3f},"
                f"{rear_slip:.3f},{front_slip:.3f},{rear_temp:.1f},"
                f"{int(is_drifting)},{session.score_accum:.2f}\n"
            )

        time.sleep(SLEEP)

except KeyboardInterrupt:
    print("\n\n" + "=" * 70)
    print("  SESSION SUMMARY")
    print("=" * 70)
    print(f"  Total drifts      : {session.total_drifts}")
    print(f"  Total drift time  : {session.total_time:.1f}s")
    print(f"  Session score     : {session.session_score:.1f} pts")
    print(f"  Best single run   : {session.best_score:.1f} pts")
    print(f"  Best angle        : {session.best_angle:.1f}deg")
    print(f"  Best speed        : {session.best_speed:.1f} km/h")
    print(f"  Best duration     : {session.best_duration:.1f}s")
    print(f"  Log saved to      : {LOG_FILE}")
    print("=" * 70)