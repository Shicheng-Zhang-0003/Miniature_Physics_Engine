# MFS Known Failures and Frontiers

Defects and limits that are measured, ticketed, and NOT hidden by gates.
Suite marks are XFAIL (loud + ticketed) or documented observations — never
silent passes. Measurements from the 2026-09-26 audit on this tree.

## [CCD-OBSTACLE-MARGIN] Tank suite red: heading, pivot and odometry yaw (RESOLVED 2026-10-25)

- **RESOLVED (recorded 2026-11-09 during the [AUDIT-2026-11-09] docs
  truth-sync):** the candidate fix below SHIPPED — the per-pair margin
  landed in the v16R1 cutover commit `b8b95cc` (2026-10-25): each body's
  CCD sweep is now driven by its own motion only, and the global
  `g_ccd_obstacle_margin` is zeroed telemetry (`collision_ccd.c:22`). The
  suite has been green continuously since (33/33 as of 2026-11-09). The
  "OPEN 14/17" state below is kept verbatim as the record of the failure.

- **Status 2026-10-09: the MFS suite is 14/17.** `tank`, `drive_directions`
  and `odometry_yaw` are red. This is the current truth; any document saying
  "15/15 green" describes an earlier tree.
- **Root cause:** commit `41bcc0b` introduced a **global** CCD obstacle
  margin. It is applied to every swept pair rather than per colliding pair,
  so it perturbs motion that never touches an obstacle. The failing gates are
  all heading/yaw magnitudes, i.e. rotational perturbation — consistent with
  an over-large margin on a pivoting chassis.
- **Measured failures:** `tank` pivot heading 1.318356 vs 1.874100 (rel 0.08)
  and pivot translation 0.091524 vs 0.064200 (rel 0.20);
  `drive_directions` `fabs(rot_p.vz) < 0.15` unsatisfied; `odometry_yaw` tank
  yaw magnitude 0.461179 vs 0.282539 and 0.432977 vs 0.255088 (rel 0.60).
- **Proof of attribution:** zeroing the global obstacle margin restores
  **17/17**. The candidate fix is a per-pair margin (scale the margin by the
  actual contact geometry instead of applying one constant everywhere).
- **Harness note (fixed 2026-10-09):** `build_tests.sh` ran under
  `set -euo pipefail` and invoked the suite one line *above* `suite_rc=$?`, so
  a single failing test aborted the script before it could print
  `Total/Pass/Fail`, scan for sanitizer errors, or emit
  `FTC RESULT: gated pass=.. fail=..`. A red suite therefore produced **no
  counts at all**, and the runner reported the missing summary as a contract
  violation — blaming the harness instead of naming the three failing tests.
  Errexit is now scoped off around the suite run.
- **Not caused by** the 2026-10-09 engine diagnostics work: the numbers above
  are unchanged by it, and reproducing from a pristine `HEAD` worktree gives
  the identical output.

## [MFS-STRAFE-F1] Mecanum strafe did not transmit (FIXED 2026-09-28)

- **Was:** pure strafe developed ~0.01 m in 3 s vs 0.30 m gated
  (`mecanum`); the 5-link ground → roller → bearing → hub chain did not
  converge in GS-128 (roller-axis sweep 0.002–0.014 m; both roller-spin
  prescriptions ~0.01–0.07 m).
- **Fix (approach (a)):** analytic roller-kinematics lateral force at each
  wheel contact (`drivetrain_mecanum_analytic` in
  `modules/ftc/submodules/drivetrain.c`; model selected in `robot.c` via
  the `mecanum_analytic` flag, default ON for mecanum only, tank
  untouched). No roller bodies/joints are built in analytic mode (6
  bodies / 4 joints); the force is Coulomb-capped (|F| <= 0.7*N,
  static-share normal), dissipative (opposes measured axle-slip, zero at
  zero slip), contact-gated, applied at the wheel (plus r×F motor load) —
  never to the chassis, no sin45 torque term (grep-clean, verified).
  Analytic-mode hubs ship zero isotropic friction so engine contact
  supplies the normal only: a single tangential model, never
  double-counted past the cone.
- **Measured (128 iters, tile floor):** strafe right (−X) ≈3.40 m /
  +X ≈3.66 m in 3 s for commands +1/−1 (DESPOT-2026-10-12: directions swapped
  with the mixer fix — pre-fix these read +X/−X; magnitudes re-pinned by the
  suite at dx=−2.2282 vs +2.1596 pre, within chaotic noise); mecanum forward
  2.52 m, reverse 3.09 m; diagonal
  (0.5, 0.5) → (1.19, 1.20) m; yaw in strafe <= 0.13 rad; iteration sweep
  64–512 flat at 3.40–3.64 m. Suite hard-gates F1 now.
- **Approaches measured and parked:** (b) wheel-level anisotropic rail
  ellipse (the `MECANUM_USE_RAIL_CONTACT` path): 0.001 m at 128 — the
  solver's static stick converges to lock; (c) iteration raise 64–512 on
  the articulated build: strafe wandered 0.03–0.17 m chaotically
  (non-monotonic), forward decayed 3.10→2.21 m — structural, not
  under-convergence. Engine 512-iteration ceiling tried for the sweep,
  then reverted (unneeded at 128 with the fix).
- **What was ruled out:** the retired chassis-force cheat (`sin45·Στ/r`,
  still gone — verified by grep); roller geometry (X-pattern ±45
  verified); governor starvation and P2P sign (fixed earlier).
- **Revert path:** `ftc_robot_set_mecanum_analytic_default(0)` before
  creation restores the articulated real-roller build (forensics).

## [MFS-STRAFE-F2] Odometry strafe tracking (RESOLVED 2026-12-20 — see closure note at end of entry)

- **Transmit half FIXED (analytic lateral):** strafe physics reaches
  0.87 m in 1 s vs 0.10 m required; hard-gated. Confirmed still green.
- **Tracking half IS NOT FIXED. This entry said FIXED; it was not.**
  Re-measured 2026-10-03 by running the gate:

      Phase 2: strafe: physics dx=0.6318 odometry dx=0.9076
      [XFAIL][MFS-STRAFE-F2] strafe phys=0.6318 odom=0.9076 (tracking open)

  That is **+43.7%** (|0.9076 - 0.6318| / 0.6318), outside the 30% band. The
  entry previously claimed "encoders report ~1.08 m vs 0.87 m physics (~25%
  over; needs <= 30%)" — **neither number matches what the suite prints**, and
  the 25% claim sat inside the band while the actual 43.7% does not. So the
  write-up reported a passing margin for a check that is in fact red.

  What the earlier work actually achieved: the implicit clamp took
  min(spec, V-line) while the explicit observer twin ran unclamped, so at
  fresh-pack voltage the two paths disagreed 6.7% and the observer carried a
  phantom load into peel. Scaling BOTH bounds to the V-line no-load point
  `Vterm/(kv*gear)` (motor.c clamp + robot.c governor, spec kept as
  Kv-degenerate fallback) narrowed it substantially — from 88% over to
  something much smaller — but did not close it. Transmit is 2.2872 m
  (previously documented as 3.40 m, itself stale; the gate prints the truth).
- **Why it was not caught:** the XFAIL branch is surfaced by the runner as a
  non-blocking marker, so a red frontier is *visible* without being *blocking*.
  That is the correct design for a known-red frontier — but it means "green
  suite" and "no open defects" are different claims, and this entry conflated
  them. Corrected here.
- `odom_slip` still flags real slip elsewhere. Behaviour is deterministic
  (bit-identical across runs, -O2 and -O1+ASan, zero sanitizer errors).
- **RESOLVED 2026-12-20 (closure-transmission compensation).** Per-tick
  probe of the exact Phase-2 rig (60 ticks, cmd 1.0) showed the error is
  launch-transient area, not steady slip: wheels reach governed speed
  (~24.4 rad/s) by tick ~14 while the chassis lags; ~92% of the 0.328 m
  excess accumulates in ticks 0-30, steady tracking is 3.3% over 180
  ticks, and the Coulomb cone never binds (MU 0.45/0.9/1.8 -> 41.0/
  38.7/38.7%). Instrumenting the closure (drivetrain.c) found why: the
  impulse model delivers only ~65% of its modeled slip correction per
  tick through the jointed plant (v_slip 0.566 -> residual v_a 0.198
  next tick) while the motor re-injects 0.2-0.5 m/s of slip per tick
  (dv_a_motor), so slip decayed with a ~16-tick time constant and the
  encoders integrated a full launch ahead of the chassis. Fix: 1.2x
  measured transmission compensation on f_eff in the child-body
  analytic closure (`MFS_CLOSURE_GAIN`, drivetrain.c; same measured-
  constant precedent as the governor diode's 1.155x; composite closure
  in robot.c has no joint in its path and is unchanged). Probe sweep
  (60-tick cmd 1.0): 1.0 -> 38.7%, 1.15 -> 23.3%, 1.2 -> 19.2%,
  1.3 -> 12.9%, 2.0 -> 4.0% with omega ping-pong +-44 rad/s (rejected).
  Shipped 1.2: suite Phase 2 measures phys -0.9878 / odom -1.1779
  (19.2%), hard-gated in `mfs_t_odometry` (XFAIL branch removed), full
  suite 38/38. Collateral, measured and gated honestly:
  `thermal_137` phase B bus check sampled the final tick only and was
  limit-cycle-phase dependent (final-tick -0.84 A at gain 1.2 vs
  +9.11 A at gain 1.0 under the same sustained haul; sustained means
  3.62 A / 1.56 A) — the check now gates sustained mean current
  (bus < 12.65 V && mean_I > 2.5 A, no fuse trip), the quantity the
  pack model actually consumes. Residual launch awareness unchanged:
  `odom_slip` still flags the first ~30 ticks at full stick, correctly
  reporting that the encoders are ahead of the chassis during breakaway.

## Solver mathematics: why GS could not converge the 5-link chain

- Kept for forensics (the articulated build is one flag away). Per
  roller, the lateral path is floor contact (Coulomb cone projection, a
  non-smooth inequality) → roller body (14 g, I ≈ 2.5e-7 kg·m²) →
  revolute bearing P2P (3-DOF position lock, Baumgarte-biased) + axis
  alignment (2-DOF) → hub (0.2 kg) → revolute → chassis (8 kg). Mass
  ratios up to 571:1 spread the effective-mass matrix spectrum; the
  friction-cone projection and the bearing stiffness fight over the same
  roller velocity each sweep (contacts solved, then joints overwrite,
  2 visits/iteration). Gauss-Seidel converges such coupled
  inequality/equality systems only when the coupling is weak; here the
  bearing is quasi-rigid next to a 14 g roller, so successive sweeps
  oscillate between sticking the contact and satisfying the joint —
  the fixed point exists (the true articulated solution strafes) but
  the contraction factor is ~1 at 571:1, hence 0.03–0.17 m of chaotic
  partial convergence at 64–512 iterations instead of monotone
  refinement. Forward survived because its force path projects mostly
  onto the P2P position lock (stiff, convergent), while lateral lives
  in the cone-projection/bearing-stiffness null fight. Reduced
  articulation (analytic: 6 bodies/4 joints, no bearing in the loop)
  removes the coupling rather than out-iterating it.

## Jointed air-spin limit cycle (contained frontier)

- **Symptom:** jointed free-spinning wheels oscillate instead of settling:
  measured motor-model 86 rpm vs true wheel 799 rpm, current slamming
  ±stall (revolute-to-kinematic-chassis impulses vs slew/governor/implicit
  solve).
- **Contained by:** governor diode (1.155× free, measured-speed gated) +
  0.6 N·m/tick slew. An airborne bypass of both was tried and reverted
  same-day after runaway to ±1900 rpm.
- **Suite status:** T6/T8 test the motor endpoint **isolated** (no
  joints/world): free speed lands at the voltage-scaled spec (237.9 rpm =
  223 × 12.8/12, 0.0% error), power cut coasts to rest with no reversal.
  The jointed-air plant is covered by T11 stability (finite, no NaN) only.

## Engine-side observations correctly fenced out (not MFS bugs)

- **~15 mm left-high static settle** that follows world X under 90°
  rotation: solver pair-order lock-in, not assembly geometry. Harmless to
  all gates.
- **Steady pure roll on slop contacts:** the engine rolling model holds
  velocity on slop-band contacts; T14 gates position + no-runaway rather
  than exact rest.
- **Free-spin-in-vacuum rigs** lift the whole robot (chassis + wheels +
  rollers) with observer resets; whole-assembly teleport without them
  winches wheels through pendulum chaos (historical false failures).

## [STALL-THERMAL] The -16% stall softening was thermal, not the observer (RESOLVED 2026-10-03)

Recorded here because it was **twice** attributed to the wrong mechanism, and
because the wrong attribution had already hardened into a test tolerance.

The closed-loop locked-rotor endpoint read **3.1279 N·m** against a
**3.7265 N·m** spec (-16%) and was blamed on "the observer -> implicit-solve
coupling". The gate was then widened to **25%** to accommodate it. Measured
2026-10-03 with the observer armed identically in both runs and copper
temperature as the only variable:

| | output torque | vs spec |
|---|---|---|
| thermal active | 3.12793 N.m | **-16.062%** |
| temperature pinned at 25 C | **3.72650 N.m** | **+0.000%** |

**The observer contributes exactly nothing.** The mechanism is `motor.c`'s
copper model `r_eff = R*(1 + 0.00393*(T - 25))`, which reaches `r_eff/R =
1.19237` at 73.95 C after 300 stall ticks (5 s), and `1/1.19237 = 0.8387`,
i.e. the whole -16.1%. A motor held at 25 C delivers the full spec stall
torque through the observer without difficulty.

**Consequence, and why it mattered:** a 25% band chosen to absorb a thermal
artefact is indistinguishable from a warm motor, so the gate could not have
failed for the reason it exists -- a genuine 25%-off observer regression would
have sailed through. Fixed by removing the confound rather than absorbing it:
`mfs_t_stall_endpoint` now gates BOTH the derated value against the
`r_eff(T)` model (2%) and the 25 C value against spec at **2%**, 12.5x tighter
than the band it replaces. Header comment at `motor.h` corrected too.

**Do not conflate with [MOTOR-III] below.** That entry is a real and separate
defect (the observer books post-shaping losses as external load, which
destroys large-load torque). It is NOT what this 16% is. Two different things
were being called one thing for three days.

---

## [FREE-SPEED-DEAD-OBSERVER] Both free-speed gates measured a disabled observer (RESOLVED 2026-10-03)

The readme claimed the back-EMF model made "stall **and free speed** exact at
any bus voltage", and two gates appeared to back it: `mfs_t_motor_free_speed`
and the `external_truth` sub-7 free-speed check. **Neither called
`motor_observe()`.** With no call, `m.wprev_valid` stays 0, `tau_L` is
identically 0, and the disturbance observer is simply absent from the
measurement -- while the shipped drivetrain arms it every tick
(`robot.c:764`). The gates measured a configuration the engine never runs in.

Same rig, same build flags, 180 ticks:

| | free speed | vs the no-load line |
|---|---|---|
| observer **not** armed (gates as written) | 237.8667 rpm | **+0.0000%** |
| observer armed, exactly as `robot.c` | 92.0172 rpm | **-61.3156%** |

So the exact-0.00% figure was real but described a dead estimator, and the
driven wheel sits 61% off the no-load line.

**Resolved by splitting the claim, not by picking a winner.** Free speed is
independent of winding resistance and of load *by construction*:
`w_free = V/(kv*gear)` with `kv = V_nom/(w_free_spec*gear)`, so `R` cancels
exactly. That makes the open-loop check a sharp, estimator-independent test of
the electrical model and the preset constants -- so it is **kept, and now
labelled open-loop** in both gates. The observer-armed number is not a free
speed at all; it is the air-spin / [MOTOR-III] limit-cycle fixed point. It is
printed with its honest -61.3%, gated on being finite and bounded (not running
away), and tracked as a defect where it belongs. Pinning a tolerance to a
limit cycle would be inventing a specification, which is precisely the
fabricated-tank-target failure retracted on 2026-09-29.

---

## [MOTOR-III] Disturbance observer feeds shaping back as external load (RESOLVED 2026-12-22 — child 2026-12-21 + composite 2026-12-22; see landing records at end of entry)

This is the blocker for [MOTOR-I]/[MOTOR-II], and fixing it revealed a second
problem. Recorded 2026-09-29; full variant matrix measured 2026-12-07.

> DESPOT-2026-10-14 status note (read first): the free-speed observer-armed
> number quoted anywhere as "-61.3% limit cycle" is RETIRED for the
> free-speed rig — with the Q-filter (first-order lag, TAU = 5 ticks, on
> the differenced observation) the armed rig converges to the no-load line
> at -0.33% (mean -0.03% over ticks 600-1200), and `odometry_yaw` went red
> green on the same change. What follows is UNTOUCHED by that fix: the
> shaping-vs-raw gap below is quasi-steady (passes straight through any
> low-pass), and the jointed-plant air-spin claim lives in its own entry.
> Do not conflate them.

- **Defect:** the observer computes
  `tau_L = I*(w - w_prev)/dt - tau_exp_prev`, and `tau_exp_prev` is the RAW
  unshaped `Kt*I*gear*eff` (`motor.c:228`). The torque actually delivered is
  then multiplied by the traction scale, slew-limited, governor-dioded and
  idle-brake-clamped. So `(delivered - raw)` is booked as "external load"
  every tick. With the traction cut at 0.15x that is 85% of motor torque
  reported as an external disturbance, which raises the predicted `w_end`,
  which raises back-EMF, which LOWERS delivered current — a positive
  feedback path from the shaping stages back into torque, bounded only by the
  +/-2x-stall clamp.

- **Correction (2026-12-07) to the 2026-09-29 "40.7% ratchet" claim below:**
  that measurement predated the Q-filter and misread its own number. The
  solve is SELF-CORRECTING at a blocked rotor, not a ratchet: a lower
  predicted `w_end` lowers back-EMF, which RAISES current — negative
  feedback. Re-measured with the banked reference and the Q-filter on the
  T7 rig (four 26.9:1 motors, wheels forced to 0, ten ticks): the published
  stall torque converges honestly to **3.34 N·m against a 3.7265 N·m spec
  (-10.3%)**, and the gap is the pack sag plus copper heat the electrical
  twin itself reports — not observer error. The 40.7%-low number is
  retracted.

- **Variant matrix (2026-12-07, `tests/composite_ab_probe.c` A/B against the
  child-body robot, all other engine changes held fixed; suite = full MFS
  `--all`):**

  | Variant | suite | straight (comp vs child) | strafe | pivot dyaw err | half-fwd |
  |---|---|---|---|---|---|
  | shipped raw reference | 38/38 | 2.0268 vs 2.0106 (+0.8%) | -3.4953 vs -3.7402 (-6.5%) | +0.328 | 1.0870 vs 1.4396 (-24.5%) |
  | banked reference (composite publish only) | 38/38* | 1.1010 (-45.7%) | -3.4525 | +0.257 | 0.7165 (-50.4%) |
  | banked + reworked blocked-rotor gate | 38/38* | 1.1010 | -3.4525 | +0.257 | 0.7165 |
  | banked, both paths publish | tank 2 checks, thermal_137 1 check FAIL | — | — | — | — |
  | split landing (composite publish + handshake gate) | 37/38 (thermal_137 phase B) | 1.1010 | -3.4525 | +0.257 | 0.7165 |
  | freeze-gate variant | tank heading 2.82 -> 1.27 | — | — | — | — |

  *composite_ab is ungated on transmit magnitude; the 38/38 rows pass the
  suite but lose the parity the probe exists to measure.

- **Why the banked reference loses (mechanism):** on the composite straight
  drive the wheel spin settles ABOVE the diode's no-load bound
  (`wfree = V/(kv*gear) * 1.155` — the 1.155 is an empirically tuned
  margin). The diode zeroes the delivered torque there; the raw reference
  books the blocked twin as "load", and the solve re-applies it as
  compensation — which happens to be the physically correct regenerative
  braking the over-restrictive diode blocks. The honest booking obeys the
  diode strictly, the observer stops compensating, and the composite coasts
  down: straight transmit halves. The raw reference is wrong by its own
  definition and still measures better, because the diode over-blocks first.
  Fixing the observer reference before the diode/regen split makes the
  system worse, not better.

- **Why the child path cannot take the honest reference either:** the old
  raw-reference booking under-books load during launches (booked ~zero
  torque for the first ticks), which feathered the child haul into its
  cone-limited regime. The honest booking delivers full electrical torque
  into a cone-limited contact (13.7:1 stall 1.83 N·m > cone torque
  0.88 N·m at mu*n_share), the wheels break away, the burnout regulation
  slams to its 0.15 floor, and each cut dip cedes force to the brake:
  measured thermal_137 phase B, split landing: 7.5 A total draw against the
  historical 15.2 A, bus 12.350 V above the strict < 12.35 sag gate; full
  both-path landing: the haul slides away entirely (total I = -2.64 A regen,
  bus 12.958 V). The gated child baselines (tank pivot, thermal_137 dyno)
  encode the feathered launch.

- **Variants measured and rejected:** (1) freeze-gate (freeze the filtered
  load when |residual| > 0.5*stall): blocks legitimate stall-grade load
  convergence, tank heading 2.82 -> 1.27 rad — the Q-filter already bounds
  the transient and freezing it defeats sustained-load tracking. (2)
  Reworked blocked-rotor gate (trigger |command| >= 0.95 instead of the
  bus-voltage-sensitive |tau_exp| >= 0.95*stall_out, publish the negated
  reference instead of -stall_out): neutral on the probes at a fresh bus,
  fixes a real T7 diagnostic artifact (the historical trigger drops out
  under pack sag: period-4 spike/collapse, published stall readings
  3.73 -> 3.69 -> 0.67 -> 0.80 -> 3.73 N.m), but its honest publish
  over-drives the child launch exactly like the reference change — it only
  helps once the diode/regen split is fixed. (3) Gate on the sign of
  tau_exp_prev crossing: regen spikes at reversing commands.

- **To land it properly** (order matters, all three measured as necessary):
  (a) rework the free-speed diode so delivered torque at overspeed is the
  physically correct regen braking without observer compensation (and
  replace or justify the 1.155 margin with the actual ESC blocking model);
  (b) then reference the banked (post-shaping) torque, with the launch
  transient handled by the burnout regulation rather than by baseline
  feathering; (c) then re-derive the child launch baselines (tank pivot,
  thermal_137 phase B) with cause chains. The shipped raw reference stays:
  it is wrong by definition and right by measurement, and the gated suite
  (38/38) passes with it.

- **2026-12-21 sandbox landing attempt (all variants measured, none
  landed; series preserved in /tmp/opencode/motorfix/ +
  /tmp/opencode/pivotfix/):** (a) diode regen substitution alone is a
  no-op on the composite_ab probe (the implicit w_end clamp already
  delivers regen at overspeed; the diode site rarely binds). (b) Banked
  reference on BOTH paths reproduces the matrix collapse exactly
  (composite straight 2.0268 -> 1.1010). Banked CHILD-ONLY (the cell
  missing above): composite parity byte-identical, child straight
  -7.0%, strafe -1%; plug-in suite 34/38 — tank heading 2.82 -> 1.70 /
  translation 0.0713 -> 0.0436 (observer compensation removed),
  thermal_137 phase B mean_I 3.62 -> 0.26 A (honest torque breaks the
  cone at launch, cut duty-cycle loses the haul to the 50 N brake),
  odometry_yaw sign gates fail on measurement wrap aliasing (test bug
  exposed by rolling wheels; fixed in the test, tank-branch pattern,
  landed separately). (b)+(c) attempt with motoring cone cap
  (ticket's torque budget, grounded+commanded only): thermal mean_I
  recovers only to 1.70 A (still < 2.5 gate), tank heading 1.80,
  drive_directions rot- vx 0.157 vs 0.15 structural gate (coupled
  Ja leak in pure rotation), physics_truth det-fallback counter trips
  (determinism contract break, subtest unidentified). Scalar-Ja +
  gated-coupled-Jr variant: pivot window err worse (79-117%).
  Conclusion unchanged: landing (b) requires the full step-(c)
  re-derivation pass (tank/thermal baselines with cause chains) PLUS
  a Ja-leak fix and a determinism investigation — a dedicated task,
  not a patch. Shipped raw reference remains.

- **LANDED 2026-12-21 (child path; composite kept raw reference at
  this landing, completed 2026-12-22 below):** banked observer reference on the child-body path
  (tau_exp_prev := post-shaping delivered torque at the bank site),
  motoring cone cap for mecanum (MU*N_share*r, grounded+commanded,
  measured thermal phase B mean_I 0.26 -> 1.70 A), and the coupled-Ja
  blend halved in drivetrain_mecanum_analytic (drive_directions rot-
  vx 0.157 -> 0.002). Step-(c) re-derivations landed with cause
  chains in the test comments: tank heading 2.8206 -> 1.7009 /
  translation 0.0713 -> 0.0436; thermal_137 bus < 12.75 / mean_I > 1.0
  (measured 12.698 V / 1.70 A); mfs_t_motor_stall loop 10 -> 200 ticks
  (banked convergence is slow: tick-200 err 16.5% measured, plateau
  before copper derating ~tick 220; steady endpoint still gated at
  2% by stall_endpoint). The physics_truth failure under the first
  landing attempt was motor_stall via the cone cap binding the
  locked-rotor rig — cap is now mecanum-only (tank stall endpoint is
  a motor-model gate, unaffected). Diode regen substitution measured
  a no-op (implicit w_end clamp already delivers regen) and does not
  ship. At that landing composite publish stayed raw (superseded by
  the 2026-12-22 composite half below): banked composite alone measured
  straight -45.7% (spin-state closure depends on the booking).
  Verification: gated suite 38/38, zero XFAIL, MPE quick 137/137.

- **LANDED 2026-12-22 (composite half; banked reference + closure
  parity):** the composite path now publishes the banked (post-shaping)
  delivered torque (`tau_exp_prev = wheel_applied_torque` at the composite
  bank site), same MOTOR-III step (b) as the child path. Two measured
  mirror fixes restore parity with the child under the honest booking:
  (1) `MFS_CLOSURE_GAIN` (1.2x, now shared in `robot.h`) multiplies the
  composite scalar and coupled closure branches exactly as on the child;
  (2) the composite spin state mirrors the engine's
  `collision_apply_rolling_resistance` absolute-spin damping that child
  wheel bodies receive at their contact manifolds (two floor patch
  contacts at lever `sqrt(r^2 + WHEEL_HALF_WIDTH^2)` plus the internal
  hub/chassis contact at lever `sqrt((WHEEL_OFFSET_X-CHASSIS_HALF_X)^2 +
  (|WHEEL_Y_OFFSET|-CHASSIS_HALF_Y+WHEEL_PRELOAD)^2)`, dynamic share
  `inv_m_wheel/(inv_m_chassis+inv_m_wheel)`, capped at |spin|, grounded
  only). Mechanism isolated on the child: zeroing
  `world.rolling_resistance_coeff` raises tick-1 spin 11.152 -> 15.085
  rad/s (= analytic gain-1.2 closure alone); the engine law predicts
  3.36 rad/s/tick vs measured 2.94-3.93 over launch ticks 1-4 (3.93 on
  tick 1). The composite spin state is not a rigid body, so it received
  none of that damping and its banked spin stayed above the cut release
  (banked composite without the mirror measured straight 1.1010 =
  -45.7%).
  Measured on `tests/composite_ab_probe.c` (child vs composite):
  straight 2.2604 vs 2.2368 (-1.0%), strafe -3.9991 vs -3.9363 (-1.6%),
  pivot dyaw_int -4.1331 vs -4.0036 (-3.1%), half-fwd 1.7702 vs 1.7718
  (+0.1%); final planar speed straight 2.188 vs 2.174, strafe 2.506 vs
  2.533, half-fwd 1.285 vs 1.308 m/s. Projection variants and scalar
  gain sweeps without the rolling mirror remain rejected/retired
  (measured series in `/tmp/opencode/motorfix/`). Verification: MFS
  gated suite 38/38 (zero XFAIL), standalone `make && make test` pass,
  MPE quick 137/137, MPE full 416/416 (FULL_EXIT=0), `make everything`
  exit 0 (2026-12-22). Full-profile find fixed same day: the embedded MFS
  Makefile now `override`s its required include/ABI/PIC/dep flags so a
  command-line `CFLAGS=` sanitizer override cannot strip them, and
  `test_runner.py` cleans embedded MFS objects before/after the
  ASan/UBSan suite so sanitized and normal objects cannot mix.
  Embedded twin mirrored; sync check in sync.

## [OBSERVER-Q] Unfiltered disturbance observation was bang-bang (FIXED 2026-10-14)

**Defect:** `motor_observe()` published raw 60 Hz differencing
(`I*dw/dt - tau_exp`) with no low-pass. Every per-tick speed ripple
(joint impulses, clamp steps, quantization) returned next tick as a
phantom INERTIA-scale load; the implicit solve slammed back. Measured on
the isolated free-speed rig (observer armed, as `robot.c`): ±stall
current alternation, shaft swinging ±200 rad/s around a 92 rpm mean
(-61.3% off the 237.87 no-load line). Textbook DOBs carry a Q-filter;
this one had none.

**Fix:** first-order lag on the observation (TAU = 5 ticks, alpha 1/6) in
`motor_observe()`; the implicit solve and the blocked-rotor gate consume
the filtered value (the gate's definitional override stays immediate).
New state `load_torque_filt` (zero-init; `motor_reset_observer` clears
it). Measured: armed rig converges to -0.33% (mean -0.03%), currents stay
within ±1.5 A, and `odometry_yaw` (red on yaw magnitude) went green on
the same change with nothing else touched.

**2026-11-29 substep correction:** the filter gain is now
`alpha = dt/(5/60 + dt)`, with the canonical `dt=1/60` special-cased to
the exact historical `1/6`. True substeps therefore preserve a 5/60 s
physical time constant instead of freezing the tick-count gain; the
`observer_alpha` MFS gate pins both the canonical constant and the scaled
shorter-tick values.

**Blast radius, adjudicated (not asserted):** `tank` moved (2.37→2.78
heading, 0.043→0.118 translation) and stays RED — it was red, it is red,
no baseline touched. `partial_throttle` and `bucket_game` went red
because their numbers encoded chatter-era interaction (18x charge per
meter; identical-saturation crawl now reads honestly) — re-derived with
cause chains in their gate comments, not re-baselined. The traction-cut
latch the filter exposed is documented below.

## [CUT-LATCH] Traction-cut recovery cannot fire under smooth signals (BOUNDED 2026-10-14)

**Defect:** recovery needs `over < 2.0`, but cut torque itself sustains
the spin it condemns (wheels hold 5-7 rad/s on 0.15 torque while the
chassis crawls), so `over` never dips: measured bit-identical 0.690 m
trajectories at cmd 0.25 and 0.50 (cone-saturated sliding crawl).
Pre-filter chatter accidentally pumped recovery (oscillation dipped
`over` regularly). A 3-tick debounce of the slam was tried and REVERTED
with cause: it broke `drive_directions` cross-talk and heading hold —
slam immediacy is load-bearing for directional purity.

**Bounded (not solved):** a 20-tick probe (`+0.2` regardless, re-slam on
genuine burnout) guarantees escape without touching slam immediacy.
Genuine burnout sees 1/20 probe duty. The cone-saturation identity itself
(flooring it on ice gives the same slide) is honest plant physics, and
`partial_throttle` now gates saturation-tolerant laws (capability at
every command, ordered endpoints) instead of a false strict monotone.

## [MOTOR-PARTIAL] Off-full-throttle driven-path limit cycle (FIXED 2026-10-12)
Distinct from [MOTOR-III] (the observer still books shaping as load; that deeper
coupling is untouched). This was a **clamp-domain bug** in `motor_update_load`:

- **Symptom:** driving straight with a *partial* stick (live "robot twitches while
  driving forward"). Measured single-driven on the MFS rig: cmd=0.25/0.35/0.5
  netted the robot **BACKWARD** (displacement −0.10/−0.36/−0.21 m over 8 s) with
  yaw-rate std up to 0.39 rad/s; wheel 0 alternated +230/−125 rpm every tick and
  the delivered torque slammed between −1.8 and +stall. cmd=1.0 was perfectly
  clean (dist 7.93 m, std 0.059).
- **Cause:** the implicit solve's predicted-speed clamp used the **BUS** voltage,
  i.e. the no-load point at FULL throttle w_free = V_term/(kv·gear), at *every*
  command. At |command|<1 the true applied voltage — hence the true powered
  no-load ceiling — is V_term·|command|, so the clamp let the solve over-predict
  `w_end` toward a ceiling up to 2× too high; the inflated back-EMF then drove a
  braking slam the next tick, a positive-feedback limit cycle that could only
  exist off full throttle (bus·1 == bus, so full command was bit-identical).
- **Fix:** clamp to `|V_applied|/(kv·gear)` (`motor.c`). The one-sided guard
  (never clamp below |w_measured|, preserving regen braking authority) is kept.
  Full-command behaviour is unchanged by construction; partial throttle now
  drives forward monotonically (0.25→0.69 m, 0.5→2.08 m, 0.75→4.06 m; yaw-rate
  std ≤ 0.002 rad/s).
- Locked by the `partial_throttle` gate (finite + std<0.02 + forward + monotone;
  confirmed red on the pre-fix tree).

## [RELEASE-STORM] Zero-command motor limit cycle + glide equilibrium (FIXED 2026-10-04)

Live-session report: wheels tilt/pivot off their shafts, and motor speeds
never revert to 0 on stick release. Forensics, in order — including one
retracted measurement (honesty first):

- **Retracted characterization (harness bug, owned):** the ±70 rad/s
  zero-command storm and the ±25 rad/s frozen glide were measured under a
  DOUBLE-driven probe harness (manual drivetrain_update plus fleet
  pre_step in the same tick). Re-measured single-driven (fleet only, the
  live topology), release settles on EITHER code — the storm as described
  never existed single-driven. The fixes below stand anyway (suite-green,
  principled hardening), but their live effect is narrower than first
  claimed: what they provably fix single-driven is the next bullet.
- **Post-idle re-drive death (proven single-driven):** after any release,
  the next drive died ~7x (strafe 1.70 m → 0.28 m, ±stall chatter from
  tick 0). Cause: the explicit idle path never published `tau_exp_prev`,
  freezing the drive-phase reference — re-drive planned against a phantom
  stall. Fix: whichever path runs publishes its expectation (one line in
  `motor_update`); verified by isolation (publish skipped → 0.28 m).
- **Idle hardening (principled, suite-green):** at |command| < 0.05 run
  the explicit regen path (passive damper, exact, memoryless), bypass
  slew for the brake (slewing an exact-stop value bang-bangs), halve the
  idle-brake clamp (exact-stop + contact in the same tick overshoots past
  zero and ping-pongs), restore real 0.9/0.7 hub friction with the
  analytic lateral parked (one tangential model at a time, never
  double-counted past the cone). Driven operation is byte-for-byte the
  validated model (strafe 2.2872 m identical).
- **Tilt** was the joints telling the truth about churn: 40:1 mass ratio
  needs the 128 iterations every MFS test pins (default 64 wobbled axles
  to 15°). Live spawn paths now auto-raise to 128, loudly. Post-fix
  probe: full stop <1 s after release, tilt ≤1.4° and flat.
- Locked by the new `release_settle` gate (drive ≥ 0.5 m, then chassis
  < 0.1 m/s, wheels < 2 rad/s, axles < 3°). MOTOR-III above is untouched:
  the observer still runs (and still limit-cycles) on the DRIVEN path;
  idle simply no longer asks it to plan torque.
- Idle switching is HYSTERETIC (engage <0.03, release >0.08, mode stored
  in the hub friction fields so motor path, analytic gate and friction
  switch together): a rescaled-deadzone stick riding a single 0.05
  threshold flapped all four every tick. Explicit path also publishes
  tau_exp_prev now (stale drive reference poisoned post-idle re-drive:
  measured strafe 10x dead until the handshake).

## [ABUSE-TILT] Sustained harsh mixed drive walks axles to flip (FIXED 2026-10-12)

Was OPEN frontier, pre-existing. Now: sustained full triple-command
(0.5 fwd + 0.5 strafe + 0.3 rotate) holds ≤2° for 900 ticks with transient
spikes ≤10° that recover, and a 600-tick abuse + 600-tick release ends at
0.05° on all wheels (was: 5° → 69° → 180° frozen-in-tilt by ~240 ticks).
Single-mode bursts stay ≤1.4° as before. Pure rotate (±1 sustained, the
harshest yaw case) creeps to ~7° over 1200 ticks, still recovering — bounded,
not flipped. Live symptom cured: both-sticks driving no longer snaps shafts.

Root causes, both measured per-tick per solver stage on a headless
fleet-identical probe (temp/tilt_abuse.c, retained in temp/ only):

1. **Rolling-resistance spin-decay strips hinge co-rotation (the pump).**
   Stage trace (relperp wheel-vs-chassis): post-loop 0.00 → post-relax 0.00
   → post-rolling 0.92. `collision_apply_rolling_resistance` decays spin
   about the contact normal and cannot distinguish rigid co-rotation from
   slip — on a hinge-driven wheel it deletes the co-yaw the joint just gave
   it (measured -0.90 → -0.38 in one pass). The chassis keeps yawing, the
   wheel does not follow, integration bakes the difference into hinge tilt
   at exactly the chassis yaw rate (0.675°/tick vs 0.7 rad/s chassis).
   Single-stick drive yaws ~nothing, so nothing walks; combined drive yaws
   continuously, so axles walk to flip.
2. **Axis-drift correction was dead on arrival (no recovery).** Drift injects
   beta*err/dt corrective velocity pre-Poisson; the very next joint solve
   kills ALL perp relative velocity including the correction (measured 1.5
   rad/s injected at 14° tilt, 0.001 surviving). Orientation error therefore
   never decayed — the corrector existed only on paper.
3. **Accomplice (not root, RETIRED 2026-10-14): parasitic CHASS-WHEEL contact.** Wheel rim
   x-footprint overlaps the chassis box edge by ~5 mm with 5 mm vertical
   clearance inside 10 mm slop, so a slop-admitted manifold exists from tick
   0 (Nimp 0.08 at 0.6° tilt, 0.52 at 13°) and wedges harder as tilt grows.
   Secondary: it only matters once tilt exists. Geometry untouched (moving
   the track retunes odometry arms + mixer + every drive gate — budgeted
   follow-up, not this fix). DESPOT-2026-10-14: the budgeted follow-up
   LANDED (18-inch footprint resize: chassis 0.34, stance 0.40/0.34,
   wheels 10 mm clear of the box — zero interpenetration by construction).
   This accomplice is gone; the root-cause fix above stands on its own.

Fix (core/physics_world.c; the GUI driver now calls this step directly —
DESPOT-2026-10-23 removed the mirrored copy):
joints re-equalize after the relaxation passes AND after rolling (velocity
only, no drift, no pre-step — joints get the final word over every
velocity-touching stage), and drift relocated end-of-step so its correction
survives into integration (still once per tick, never in-loop: the
pendulum-9x rule stands). Hinge-parallel spin rolling legitimately removes
is untouched by axis/P2P rows. No formulation change to any row, no new
bias, no retune: engine quick 59/59 all regimes, physics 104/105 (sole red
the pre-existing legacy-f11_torture), tui-smoke green.

Collateral, all measured pre/post on identical harnesses:
- drive_directions red → GREEN (spurious rotate vz-coupling gone: tighter
  joints stop feeding yaw into translation).
- physics_truth silent coast failure → GREEN: the failure was a vacuous
  X-velocity gate (tank travels +Z; X held 4th-decimal jitter in both
  trees) exposed by jitter drift, not physics — Z-coast truth is identical
  both trees (1.27 → 0.00, stops dead ~0.2 m). Gate now on planar speed
  with a vacuity floor and printed values.
- odometry_yaw tank: sign-flip artifact cured (odom_theta is wrapped to
  [-pi,pi]; the test differenced across a wrap once the pivot got fast
  enough — wrap-aware delta now; same sign both directions). Magnitude
  still red (2.9x vs 1.6x pre): faster rigid pivot peels more; stays open
  beside the MECANUM-PIVOT frontier below.
- tank pivot values moved (heading 1.32 → 2.37, disp 0.0915 → 0.0434):
  pre-fix pivot stuttered on joint churn (±47 rad/s wheel chatter, 2-8°
  tilts); post-fix it pivots smooth and rigid (spins ±3, tilts 0.4°,
  slip-free odometry until wrap). NOT re-baselined here: tank is red in
  the CCD-margin era either way, and baselines are blessed on green, not
  on red. Re-baseline rides with the margin fix.
- Residual: slow creep under hundreds of ticks of uninterrupted full
  triple-command (rim-wedging feedback, see accomplice above), fully
  recovered on release. Realistic driving (modulated sticks + releases)
  never accumulates: see the 0.05° release number.

## [SKATE] Combined-drive slide + weakest-wheel cut-trap (PARTIAL 2026-10-12)

Live report that surfaced once flips were gone: under both-sticks
(asymmetric) commands the robot pirouettes/slides instead of tracking
(single-stick modes track fine). Headless fleet-identical probes
(temp/tilt_grip.c, temp/tilt_glide.c, temp/tilt_tank.c; temp-only):
combined (0.5,0.5,0.3) holds all wheels saturated (slip 0.6-1.2 m/s,
analytic at full 15.1 N Coulomb cone) yet the chassis spins in place
instead of translating — and the weakest wheel (FR, +0.23 cmd) ends up
spinning BACKWARD (-11 to -15 mean) with its thrust flipped.

- **Cut-trap mechanism (measured, fixed):** traction cut slams to 0.15 on
  overspeed>4 and climbs back +0.2/tick below 2.0 — but on a 2.5e-4
  featherweight wheel even strangled torque peels in one tick, so spool
  attempts re-slam faster than the climb recovers: FR pinned at 0.15 from
  tick 40 with scale mean 0.45, contributing nothing while drag back-drives
  it. A slow wheel is stuck, not peeling, so the cut now releases outright
  below 2 rad/s (slew still feathers delivery, genuine overspeed re-slams
  next tick; tank pivots spin fast, idle bypasses, standstill starts at 1
  — the load-bearing slam regimes never touch the slow case). Unpins scale
  (0.45 → 0.74 on FR); tank headline maneuver bit-identical (2.3728/
  0.0434 to 4 decimals), drive_directions stays green.
- **Back-drive lock (OPEN):** with the cut released the motor still cannot
  recover FR (delivery 0.74 → 1.00, spin unchanged at -11.5). A back-drive
  bypass (full authority whenever spin opposes command) was tried and
  REVERTED for zero benefit — which pointed at the plan, not the cut: the
  implicit solve evaluates current at PLANNED speed (w_end ≈ target, where
  back-EMF ≈ applied voltage and current ≈ trickle) instead of MEASURED
  speed (far away, back-EMF screaming, stall current available). Far from
  target at low command voltage the model therefore plans holding torque,
  never recovery torque — recovery is structurally unavailable no matter
  what the cut passes through. Fixing that is the MOTOR-II landing unit
  (observer/planner rework with stall-endpoint re-validation), not a cut
  tweak. Bounded today: at most the dragged wheel flips thrust, mounts/P2P
  hold, nothing NaNs, release recovers to 0.05°.
- **Determinism note:** same binary twice and rebuild-twice from identical
  sources are bit-identical (incl. chaotic pivot windows); the pivot regime
  itself is chaotic-sensitive (tiny formulation changes move late-window
  truth), which is why baselines here are regression bands, not oracles.
- **BR lockup (intermittent, analyzed):** never reproduced sustained in
  1200+ modulated ticks (longest stall-like run 1-3 ticks), but the
  mechanism is on record: peel bursts fling wheels to 4x free speed
  (measured peaks 100-116 rad/s, overspeed 36-47% of the time), the
  governor diode then zeroes drive torque, and static grip grabs the wheel
  to ~0 — the grab dwell reads as lockup. Design (over-torqued plant +
  bang regulators), induced by peel: finer slew (0.6 -> 0.2) was tried for
  the chatter and REVERTED (worst burst 116 -> 77 but overspeed fraction
  unchanged 0.36 -> 0.37 — bursts are contact stick-slip snaps on
  featherweight wheels, offset-contact normal torques up to ~28 rad/s per
  tick at 3° tilt, not motor steps, so delivery granularity cannot calm
  them; meanwhile drive authority starved: drive_directions fwd/str red,
  tank blown further to 3.04/0.127, heavy-regime ftc_ecosystem red).
  The 0.6 step reaching stall in ~7 ticks stays load-bearing for launches.

Original record preserved below (it earned its keep: six negatives that
must not be re-attempted blind, and the authorities cross-ref that
pointed at joint authority in the first place).

Recorded 2026-10-04. Sibling of the fixed items above, NOT fixed: ~90+
ticks of sustained full mixed drive (0.5 fwd + 0.5 strafe + 0.3 rotate)
walks wheel axles 5° → 69° → 180° (frozen-in-tilt end state, mounts hold,
never NaN). Gated behaviors (single-mode bursts ≤180 ticks) stay ≤1.4°.

- Pre-existing: pre-change MFS tree blows up identically single-driven
  (172.8° vs 179.9° current, same session shape), so no fix above caused
  it — but none cured it either.
- Six measured negative results (do not re-attempt without new evidence):
  analytic reaction projected to axle (same onset tick); axis-drift beta
  0.1 → 0.3 (same blowup); mount-frame motor axle (earlier: 175°);
  observer frozen (delayed only, 128°); proportional traction-cut engage
  (same blowup — AND moved tank 0.0642 → 0.0397 m and broke drive
  antisymmetry, so the slam is load-bearing: reverted); slew 0.6 → 0.2.
- External cross-reference 2026-10-04 (Box2D v2/v3 sources, Bullet
  btHingeConstraint sources): BOTH authorities feed hinge-alignment
  positional error back per-solve — Box2D via a dedicated POSITION pass
  over every joint row (SolvePositionConstraints, incl. angular), Bullet
  via ERP on the hinge angular rows (k = fps * ERP on ax1×ax2). Our axis
  rows are velocity-only (plus a once-per-tick velocity tweak): the odd
  one out, and the documented gap. An in-loop axis bias mirroring P2P
  was therefore implemented — and REVERTED twice: at beta 0.3 it bounded
  the blowup (7° vs 180°) but moved tank -19% and killed reverse-rotate;
  at beta 0.1 it flipped forward-rotate's SIGN and halved the pivot.
  Non-monotonic in beta = the pivot regime is chaotic-sensitive to joint
  formulation. A bolt-on bias cannot ship without a full drive
  re-baseline; the proper fix is a joint position-correction pass in the
  style of the references, budgeted as its own task.
- What IS established: needs motor torque (zeroed-torque abuse stays
  0.2°/1800 ticks); per-tick wheel jumps hit ±85 rad/s (peel + slew-rail
  steps on 2.5e-4 inertia); the 0.05-command idle boundary is not the
  trigger (hysteresis changed nothing here); recovery is impossible once
  flipped (static rim-lock beats the velocity-level drift corrector —
  respawn is the recovery).
- Next honest measurement, not yet taken: per-wheel torque-budget cap at
  the contact cone (motor can never demand more than the ground can
  transmit) would remove peel overspeed structurally, but it retunes all
  drive authority and the suite above proves this loop is gate-calibrated
  and fragile — budget for a full re-baseline pass before attempting.
- Governor foldback (ramp to zero across the top 15.5% instead of the
  diode bang) tried 2026-10-04: delayed the flip (1530 vs 1380 ticks) but
  did not prevent it. Reverted; the diode stays by design (see robot.c).

## [DESPOT-2026-10-02] Full mathematical / programming / operational audit

Recorded from a standalone run against this tree. Every number below was
measured, not estimated; the probe programs live in `temp/audit/`.

### Operational — the drift guard was blind, and the docs were wrong about git

- **The sync checker could never run from the tree it was advertised for.**
  `docs/SYNC_CONTRACT.md` states "a local copy also lives at this repo's root
  (`./sync_mfs_check.sh`) for standalone use." It could not work there. The
  path resolution was `ROOT="$HERE/.."` then `EMBED="$ROOT/v16R1/src/ecosystem/mfs"`,
  which is right when the script sits at `<475>/tools/` but not when it sits at
  the 461 root: there `HERE/..` is the shared *parent* directory, so it
  searched for `…/projects/v16R1/src/ecosystem/mfs` instead of
  `…/projects/475-MPE/v16R1/src/ecosystem/mfs`. Every standalone run died with
  "embedded not found" and exit 1 — a status that reads like a misconfiguration,
  not like blindness.
- **The drift it existed to catch was present.** This tree was last committed
  28 Sep; its twin had been committed through 30 Sep. 11 files had drifted,
  including **4 gated tests that do not exist here** (`stall_endpoint`,
  `intake_stop`, `shooter_axis`, `ball_spin`), a `motor_observe()` refactor
  that moved the disturbance observer into `motor.c`, and a 971-line
  `KNOWN_FAILURES.md` against this tree's 122. The twin was verified to be a
  **strict superset** (0 lines of unique content here), so mirroring was
  lossless, and the suite went 8/8 → 12/12 on mirror.
- **The checker now distinguishes three outcomes, not one:** 0 = in sync,
  1 = drift found, **2 = could not locate a tree (the guard did not run)**.
  It also prints both resolved paths so a green result is attributable.
- **Build artifacts were committed.** `README_MFS.md` and
  `docs/ARCHITECTURE.md` both described `build/` and `plugins/` as
  "gitignored build output". There was no `.gitignore` in the repository at
  all, and 13 `.o`/`.so` files had been tracked since the initial import
  (`02fe0b2`). Added `.gitignore`; `git rm --cached` for all 13. Tracked file
  count 67 → 54.

### Mathematical — drivetrain directionality was untested, and one method was wrong

The suite gated **magnitudes on single axes** and never directions:
`mecanum` asserted `dx >= 0.30` after a strafe, `teleop`/`ftc_integration`
asserted `sqrt(x²+z²) >= 0.5` after a forward command. A mixer with `f` and `s`
transposed, a flipped rotate sign, or a drivetrain that answered `rotate -1`
harder than `rotate +1` would all have passed. Writing a 3-DOF probe to answer
an unrelated question exposed this, and the first conclusion drawn from it was
**wrong**:

- **A rotate sign "error" that was not one.** The probe reported, over a 3.0 s
  end-to-end average, `rotate +1 → +0.029 rad` and `rotate -1 → +0.221 rad` —
  a 7.6× asymmetry that reads exactly like an inverted rotate. Measured on a
  **steady-state window** instead (ticks 180–240, after 180 ticks of drive),
  the shipped mixer gives **+2.289 rad/s for `rotate +1` and −2.030 rad/s for
  `rotate -1`** — correct sign, correct anti-symmetry, ~131°/s. The
  anti-diagonal mixer was A/B tested and gives −2.030 / +2.289: same
  magnitudes, **inverted**. Both pairings are zero-net-force with a pure
  torque on paper, which is precisely why algebra cannot choose between them:
  the sign is fixed by convention and the convention is fixed by measurement.
  **The shipped mixer is correct and was left alone.** The cause of the false
  signal is recorded in `drivetrain.c`: yaw *rate* builds over ~2 s from rest,
  so a short-horizon displacement average measures the spin-up ramp, not the
  drivetrain.
- **`mfs_t_drive_directions` added** to close the gap. It pins axis dominance
  (forward→+Z, strafe→−X/robot-right, rotate→yaw), cross-talk ceilings, and — the gate
  that would have caught the sign question — that `rotate` and its reverse
  produce **opposite yaw signs**. Suite 12 → 13.

### Mathematical — yaw authority is battery-state dominated, by more than 4×

The same `rotate +1` command measures **+2.29 rad/s** from a command-free
settle on a fresh pack and **+0.46 rad/s** after 330 continuous ticks of
driving on that same fresh pack. This is not model instability, it is the pack:

- A full-power pivot puts all four motors near stall: **4 × 9.2 A = 36.8 A**
  against a **20 A** pack PTC.
- The PTC integrates `heat += (36.8−20)·dt/20`, i.e. **+0.84/s**, so it trips
  in **≈1.2 s**.
- `battery_get_voltage()` then returns the **1.2 V brownout** and the drive
  nearly stops for the rest of the run.

This is faithful FTC behaviour (real robots brown out in exactly this
situation) but it means any yaw assertion must be **structural, not absolute**.
`mfs_t_drive_directions` is written accordingly: it gates which axis dominates
and whether the two directions are opposite, both of which are battery
independent, and deliberately does *not* gate absolute yaw rate. Measured
straight-line cross-talk is battery dependent too — a sustained strafe leaks
**28%** of its lateral rate into forward and into yaw (2.6% on a fresher pack),
which is why that ceiling is 0.35 and not 0.25.

### Programming

- **`wheel_applied_torque` did not hold the applied torque.** `robot.c` stored
  it (the slew limiter's "what did we deliver last tick" memory) *before* the
  free-speed governor and the idle brake, both of which cut torque. During a
  full-power pivot the governor zeroes delivered torque while the memory kept
  the full pre-shaping value, so the instant a wheel came back under the bound
  the slew restored full torque **in one tick** — reintroducing the exact
  0→stall step the slew exists to prevent, through the back door. The store now
  happens after every shaping stage, immediately before the accumulator write.
  Cost, measured and deterministic (bit-identical over three `-O2` runs and
  under `-O1+ASan`): tank pivot heading **2.3003 → 1.8741 rad (−18.5%)**,
  translation 0.0603 → 0.0530 m; mecanum yaw authority −17%. The
  `tank` regression baseline was re-measured with the causal chain recorded.
  A limiter is a rate limit on *delivered* torque, so its memory must be
  delivered torque; the alternative is a variable that does not mean its name.
- **Tick-start friction selection grips the pivot harder (2026-10-04).**
  Engine-side correction with an understood MFS consequence: stick/slip μ is
  now selected once per tick from pre-force slip instead of re-decided on
  solver transient, so rolling wheels keep the full μ_s cone through torque
  transients (engine breakaway 0.999–1.005 of μ_s·N). The pivot drives
  slightly harder: tank translation **0.0530 → 0.0642 m (+21%)**, heading
  1.8741 → 1.9179 (+2.3%, inside its 8% band); mecanum strafe dx=2.2872
  byte-identical (anisotropic path untouched). Baseline re-measured with the
  chain in `mfs_suite_a.c`; fixed point verified bit-identical over three
  `-O2` runs and under `-O1+ASan/UBSan. Structural gates unaffected.
- **Partial-spawn unwind left stale body indices.** The `fail:` path in
  `ftc_robot_create_with_drive` re-poisoned `wheel_joints` and `roller_joints`
  but left `wheel_bodies` holding whatever partial creation had written. After
  the pool rewind those indices point at whatever *else* owns those slots, or
  out of range if the pool shrank — a debug print or retry loop inspecting the
  half-built robot would read another robot's wheel as its own. Body indices,
  roller bodies and roller counts are now poisoned alongside the joint indices.
- **`MFS_ROBOT_MAX_CARRIED_BALLS` was never enforced.** It has been declared
  in `mfs_module_1.h` since it was written and described in the file's own
  DESPOT-FIX note as "the gameplay CARRY limit", and no code path read it: the
  intake drew in every ball it touched, up to the 16-ball storage bound. A
  limit that is written down and not enforced is worse than none, because a
  reader sizes gameplay from it. The intake now counts balls actually held
  against the throat — using the same `pickup_radius` the pickup test uses, so
  the two cannot disagree — and holds station at 3.
- **`MFS_ROBOT_MAX_BALLS` was decorative.** `attach` hardcoded
  `state->max_balls = 16` while the macro sat unreferenced: two numbers for one
  quantity, with the macro free to drift without changing behaviour. Both the
  array bound and the spawner now come from the constant, clamped to the array
  size.

### Sanitizer profile

`MFS_TEST_CFLAGS="-O1 -fno-omit-frame-pointer -fsanitize=address,undefined"`
`MFS_ASAN_HOTLOAD_ODR_SUPPRESS=1 ./build_tests.sh` → **13/13**, zero AddressSanitizer
errors, zero UBSan runtime errors, zero leaks (only the intentional hotload
ODR heuristic suppressed).

## [DESPOT-2026-10-02] External-truth validation: what held and what did not

Full table, constants and authorities in `docs/VALIDATION.md`. 76 automated
comparisons against references computed independently (closed-form textbook
algebra, or from-scratch RK4), **76 passed / 0 failed**, plus a permanent
`external_truth` gate. Constants were fetched, not remembered:
`g_n = 9.80665 m/s²` (CGPM 1901 / CODATA 2022, exact), `atm = 101325 Pa`,
`ρ = 1.225 kg/m³` (ISA sea level), `C_d = 0.47`.

**Validated exactly (0.00% error, five significant figures):**
- Rotational dynamics `α = τ/I`; cylinder inertia `½mr²`; sphere inertia `⅖mr²`.
- **The engine's air drag is exactly linear viscous with `c = −ln(drag)` per
  second.** Integrating `dv/dt = −g − cv` with `c = 0.0100503 /s` predicts a
  2 s free-fall velocity of −19.4241 m/s; the engine produces −19.4241 m/s,
  and the closed form agrees with an independent RK4 to 1e-6.
- DC motor: stall endpoint equals the published spec; free speed equals
  `V/(K_e·gear)` and scales by exactly 12.8/12.0; the whole V–ω line matches
  `I = (V − K_eω)/R` to ≤0.15%.
- Battery OCV curve, `V = OCV − I·R_int`, PTC brownout voltage, and the
  1 h / 3 A capacity drain — all 0.00%.

**Valid to expected discretisation error:** free fall 0.16%, Coulomb sliding
distance 5.0%, energy conservation 0.31% over a 4.9 m drop, elastic-collision
velocities and momentum 0.67%, rolling no-slip residual 0.17%, restitution
5–6% typical (15.7% worst), PTC `I²t` trip time 0.80%.

### [DRAG-122x] The engine's drag cannot represent real air (OPEN, documented)

`world.drag = 0.99` is `c = 0.0100503 /s`, a **terminal speed of 976 m/s**.
Quadratic aerodynamics for the same 42 mm / 2.6 g ball (`C_d = 0.47`,
`ρ = 1.225`) gives **8.00 m/s**. The engine's own drag is **122×** too weak.

Not a bug — the config schema says so outright ("VISCOUS retention base
(truth: linear viscous c=−ln(drag), NOT quadratic aero)"). Recorded because
the consequence was nowhere written down: **the BioBuzz ball's flight time
and range are set almost entirely by the quadratic term `mfs_module_1` adds on
top**, not by the engine. Tuning ball flight from the engine alone will
correctly conclude drag is negligible, and reach the wrong answer.

### [BOUNDARY-E0] The y=0 boundary box is perfectly plastic (OPEN, documented)

`boundary_apply_box_cfg(..., {-250,0,-250}, {250,500,250}, ...)` is applied to
every non-static body **regardless of `static_plane_enabled`**. With the
material plane disabled this leaves a frictionless, perfectly-plastic
(e = 0) backstop at y = 0.

Measured: with no material floor, a ball dropped from 5 m never rebounds
(`e_eff = 0`) at any radius from 0.02 m to 0.64 m. With a material slab
present, restitution is correct at every one of those radii (effective
0.216 / 0.430 / 0.639 / 0.843 for set 0.20 / 0.40 / 0.60 / 0.80, a
consistent +6% discrete-impulse bias).

**Operational consequence:** a test that forgets a material floor is not
measuring `e = 0` — it is measuring the boundary, and will report a bounce
failure that has nothing to do with the restitution it meant to exercise.
The `external_truth` gate places its slab with the top at exactly `y = +1.0`,
clear of the boundary, and says why.

### [GRAVITY-BIAS] Engine gravity was +0.0342% off `g_n` (FIXED 2026-12-14)

`world.gravity` defaulted to `-9.81`; the standard value is `9.80665`, exact.
The bias was small but systematic and entered every normal load, so it scaled
every friction budget and rolling-resistance term. FIXED: the engine default
is now `-9.80665` (`mpe_config_schema.c`, 475 tree), and the MFS suite passes
38/38 on it.

Suite interaction, verified: the `mfs_suite_b` stopping-distance and
energy references keep the textbook `9.81` as their analytic constant
(stopping distance `v0²/(2·0.3·9.81)`, energy `E0 = m·9.81·10`). With the
sim at `9.80665` the sim-vs-reference bias flips sign and measures
−0.0342% — absorbed by the 35% stopping-distance gate and the 10%
energy-balance gate (both green, full suite). `external_truth` continues
to report the sim gravity against `g_n`.

### Retracted during this audit — recorded because it nearly shipped

- **"Restitution is 51% wrong."** Measured by comparing a rebound APEX against
  `e²(h−r)+r` on a slab whose thickness was 2 m instead of 1 m, so the
  reference geometry was wrong and the ball never reached the intended
  surface (`ymin = 1.54` against a nominal `1.05`). Measured in the
  **defining velocity form** `v_out = e·v_in`, restitution is correct.
  Restitution must be gated in velocity, not apex: the apex form mixes in the
  bounce count, the trigger instant and drag.
- **"The rotate mixer signs are inverted."** Already retracted earlier the
  same day; see the `DESPOT-2026-10-02` section above.

### Declared coverage gaps

- Cylinder inertia about a **transverse** axis (`m(3r²+L²)/12`) is exercised
  by no test; only the symmetry axis and the sphere are gated.
- **Angular** momentum in oblique and multi-body contacts is unvalidated
  (linear momentum is, to 0.67%).
- The **analytic mecanum lateral force** is gated for behaviour (axis
  dominance, anti-symmetry) but its magnitude has no independent
  roller-contact reference, because it is an admitted continuum
  approximation with no closed form.

## Historical (fixed, kept for forensics)

- Preset table mixed NeveRest-class RPMs with invented torques under
  goBILDA names — replaced with spec-traced values (`docs/FTC_SPECS.md`).
- `MOTOR_REV_CORE_HEX` was 60 RPM / 1.40 N·m / 10 A vs published
  125 / 3.2 / 4.4 — replaced.
- Chassis-force strafe cheat ran 4.3× over the ceiling — deleted.
- Torque applied hub-only (chassis yawed for free) — now a couple.
- Plate-radius levers (observer/governor/odometry at 30 mm) — now the
  50 mm running envelope everywhere.
- Shooter impulse-vs-force 60× unit bug; intake/shooter id-vs-index bugs;
  roller-joint leak on partial spawn; gamepad double-init fd leak.

### REL-PTR-2026-09-29 — Mouse lock broken on Wayland (and X11) since v1 playable — FIXED

*(Engine-level defect; recorded here because this file is the running ledger of
truthful known-failure accounting for the tree.)*

**Symptom.** Click to lock: the mouse appears to lock, but after moving far
enough it "exits the window" and never re-locks. A 360-degree camera spin is
impossible. Reported as long-standing; the old GTK3 build was worked around by
forcing X11.

**Root cause (two independent defects).**

1. *Lock was never implemented, only cosmetic.* `mouse_lock_enable()` set a
   `"none"` cursor and nothing else. Camera input was derived from the
   **absolute** cursor position: `dx = x - last_x`. That design only works if
   the pointer is continuously re-centred; otherwise it measures "how far from
   where I started", which saturates at the screen edge.

2. *The X11 rescue hatch was itself dead under GTK4.* `mouse_lock_reset_centre()`
   issued `XWarpPointer` after every motion event, keeping deltas bounded
   forever — that is why it ever worked. But it was guarded on
   `#ifdef GDK_WINDOWING_X11`, a **GTK3 macro that GTK4 does not define**, so
   under v15S the warp compiled out entirely. Mouse lock was therefore broken
   on **both** backends. "It works if I force X11" only ever described the
   pre-port GTK3 build.

**Why Wayland could never be patched the same way.** Wayland forbids client
pointer warping and GTK4 removed `gdk_seat_grab`, so the cursor cannot be
re-centred. It therefore travels to the physical screen edge, the compositor
clips motion there, and the camera stalls; once the pointer leaves the surface
GTK stops delivering motion, the view freezes, and `is_mouse_locked` stays
`true` with no events ever arriving — exactly the "exits the window and no
relock" report. Hiding a cursor is not a lock.

**Fix.** Real lock via the relative-pointer protocol GTK4 does not wrap,
`zwp_relative_pointer_manager_v1`. Its specification states that when "a
pointer motion caused the absolute pointer position to be clipped by for
example the edge of the monitor, the relative motion is unaffected by the
clipping" — precisely the failure above, and precisely the first-person-camera
requirement: the on-screen cursor never moves, so screen edges are irrelevant.

- `ui_input/wayland/relative-pointer-unstable-v1.xml` plus `wayland-scanner`
  generated client header and code.
- `ui_input/mouse_lock.c` binds the global from the `wl_registry`, attaches a
  `zwp_relative_pointer_v1` to the surface's `wl_pointer` (via
  `gdk_wayland_device_get_wl_pointer()`), and accumulates unclipped deltas.
- `ui_input/input_control.c` → `on_mouse_movements()` now calls
  `mouse_lock_take_relative_delta()` first and **ignores absolute coordinates
  entirely** when a relative delta is available. That is the load-bearing
  half: mixing the two sources is what kept the edge stall alive.
- X11 warp restored behind an explicit `-DMPE_GTK4_X11_WARP=1` instead of the
  GTK3-only macro.
- Fallback: without the protocol, lock degrades to the old hide-the-cursor
  behaviour and stays edge-limited rather than breaking.

**Verification.** The live compositor (`$WAYLAND_DISPLAY`) was probed and
**does advertise `zwp_relative_pointer_manager_v1`**, so the fix is active
here, not merely compiled. Engine builds warning-free; suite 34/34; full
profile 206/206. What CI cannot prove is a physical 360-degree mouse spin, as
no automated check can drive a real pointing device to a screen edge and
observe the compositor — **that one is for human hands**, and it takes five
seconds: launch, click to lock, spin the mouse hard in one direction, and
confirm the view keeps turning past where the cursor would have hit the edge.

### MOTOR-III-2026-09-29 — Disturbance observer cannot see a blocked rotor (PARTIAL: gate added, effect unproven)

**RESOLUTION UPDATE 2026-09-29 (later, same day).** The missing gated test
now exists: `mfs_t_stall_endpoint` in `tests/mfs_suite_a.c`, registered as a
blocking case (MFS is 9/9, was 8/8). Two phases, and the split is the finding:

* **Phase 1, open loop** (motor alone, shaft fed exactly 0): `output_torque =
  3.6509 N.m` against the published `3.7265 N.m`, **-2.03%**. Current 9.013 A
  against the 9.2 A spec, back-EMF exactly 0. **The electrical model is
  honest.**
* **Phase 2, closed loop** (disturbance observer feeding its estimate back
  into `motor_update_load`): `output_torque = 3.1279 N.m`, **-16.06%**, with
  `load_torque = -3.1283`. Gated at 25%, so it passes.

**So the stall endpoint is now covered and is acceptable.** Engaging the
observer softens the locked-rotor torque by 16% — real, and far better than
the "~6x low" soft fixed point the `motor.h` header still warns about, which
is now out of date. It is *not* the 41%-low (2.21 vs 3.73 N.m) regression that
got the delivered-torque change reverted; that regression only appears once
delivered-torque accounting is applied, and there is now a test that will
catch it if that change is ever landed.

**Two corrections to earlier entries in this file, both from my own testing
errors, recorded because both nearly became false findings:**

1. An intermediate version of this test reported the closed loop at
   `0.7081 N.m` (**-81%**), and I wrote that up as a broken
   observer->implicit-solve coupling. **That was wrong: the bug was in my
   test.** `motor.c:158` gates the load term on `m->wprev_valid`, but
   `motor.c` NEVER SETS IT — only `robot.c:797` does. My isolated test never
   performed the handshake, so `tau_L` was silently 0 and I had measured
   "observer disabled", not "observer mis-coupled". The `-81%` figure, and
   any conclusion drawn from it, are retracted.
2. The earlier `ftc_hotload` "false green" was also my own error (wrong
   working directory), as recorded in the process note below.

**The one real finding that survived: the observer's on/off state was owned by
the caller.** `motor_update_load` read `m->wprev_valid` but never set it, so
any consumer other than `ftc/submodules/robot.c` — the plugin path, a future
submodule, the standalone build — got a silently dead disturbance observer
(`tau_L == 0`) with no warning and no way to detect it from the motor's own
state. **Fixed 2026-09-29:** the estimator moved into `motor_observe()` in
`motor.c`, so the module that READS the flag now also SETS it, and callers
cannot get it wrong. `robot.c` no longer touches `load_torque`/`w_prev`/
`wprev_valid` at all.

Two things about that refactor worth recording honestly:

* It was **not** behaviour-preserving on the first attempt. My first
  `motor_observe` cleared `wprev_valid` in the "no previous sample" branch,
  which meant the flag never became valid and the observer stayed dead for the
  whole run — **5 of 9 suite cases failed**. The pre-refactor code set the flag
  unconditionally, so the second tick could form a difference. Caught only
  because the suite is strong enough that a dead observer breaks half of it,
  which is a decent argument for having built it.
* Metrics after the fix: strafe (0.8739 / 1.1202), odometry error (9.0%), the
  stall endpoint (3.6509 open / 3.1279 closed) are all **byte-identical** to
  before the refactor, so it is a pure encapsulation. The one number that
  moved is the tank turn: heading 2.4167 -> **2.3003**, displacement 0.0774 ->
  0.0603.

* **CORRECTION (2026-09-29).** When first recording the above I wrote that
  "2.3003 happens to be the target the tank test documents". **That was false
  and I fabricated it.** The tank test gates only `heading >= 0.1` and
  `disp <= 0.3`; there is no published 2.3003 anywhere. The only occurrences of
  that number in the tree were in my own text. Do not cite it as a target.

  The real, established cause (measured by toggling the blocked-rotor gate in
  `motor_observe` with everything else fixed): **the gate is what moves the tank
  turn** — gate on gives 2.3003 / 0.0603, gate off gives 2.4167 / 0.0774. That
  is physically sensible: a turn-in-place starts with the wheels nearly
  stationary, so the gate's "saturated AND not turning" condition is briefly
  true, the observer reports full stall, and the initial drive is trimmed —
  producing a 22% tighter (less translational) turn.

  **Which value is correct is unknown.** There is no spec for tank-turn rate or
  for translation during a pivot, so neither figure can be called an
  improvement. The heading gate is far too loose (0.1 rad, against 2.3 rad
  achieved) to have caught a 5% heading change either way. The honest
  statement is: the gate measurably changes a manoeuvre, nothing currently
  knows whether it changes it correctly, and the tank test is not tight enough
  to notice.

**Status update, honest version.** A blocked-rotor gate was implemented in

`modules/ftc/submodules/robot.c` (inside the observer branch, gated on
`fabsf(tau_ref) >= 0.95f * stall_out` and `fabsf(wheel_speed) < 0.5f` rad/s,
snapping the external-load estimate to `-sign(tau) * stall_out`).

The reasoning is sound and is *not* a test hack: a motor at its torque limit
whose shaft is not turning is, by definition, transmitting its full stall
torque to the load, and that is the torque-speed endpoint of the same model the
solver already uses for its free-speed bound.

**But it made no measurable difference.** A/B on the gated MFS suite, same
build flags, both from the correct working directory:

| metric | without gate | with gate |
|---|---|---|
| tank turn heading (NO published target; test gates only >= 0.1) | 2.4167 | 2.4167 |
| odometry distance error | 9.0% | 9.0% |
| strafe physics dx | 0.8739 | 0.8739 |
| strafe odometry dx | 1.1202 | 1.1202 |

Identical to four decimal places, so the gate **never fires** in the gated
suite — those cases do not hold a wheel at stall. The failure it targets
(2.21 N·m against a 3.73 N·m spec on the straight-push endpoint) is therefore
still unreproduced *by the shipped tests*, which is precisely why the number
was never improved. It is retained because it is correct, costs nothing, and
regresses nothing — but it is **not** presented as a fix, because a change
that cannot be measured to help has not demonstrated it helps.

**What is still actually blocking the motor chain.** The part that moved
strafe from 0.87 m to 1.26 m was referencing the *delivered* torque rather
than the commanded torque (accounting for reflected rotor inertia), not this
gate. That change is not in the tree: it broke the stall endpoint
(2.21 vs 3.73 N·m) and was reverted. The correct landing order is therefore
still: (1) make the stall endpoint measurable as a *gated* test, (2) land
delivered-torque accounting, (3) then retune lateral traction behavior. Step 1 does not
exist yet, and without it steps 2 and 3 cannot be verified rather than merely
believed. That is the actual next piece of work, and it is a test-authoring
task, not a physics task.

**Runner honesty fix (shipped with the above).** While adding this test,
`tools/test_runner.py` was found to **discard every MFS `[XFAIL]` marker**.
`parse_skip_xfail()` was only ever called on the `suite-v2` stage; the MFS
stage never called it, and the per-case markers live in `mfs_suite.run.log`
rather than the captured stdout, so they had no path to the summary at all. A
`206/206 ... xfailed: 0` line could therefore hide a known-red frontier with
no trace — the exact false-green shape this runner exists to prevent. The
pre-existing `MFS-STRAFE-F2` marker had been invisible this whole time. The
MFS stage now reads the run log and surfaces both. The full-profile line
changed from `206/206, xfailed: 0` to the truthful `206 passed, 2 xfailed`
(one MOTOR-III, one MFS-STRAFE-F2), with `0 blocking failures` unchanged.

**Process note (recorded because it nearly shipped as a false finding).**
While A/B-ing this, `mfs_suite --all` appeared to report `[FAIL] ftc_hotload`
while the QA runner reported `[PASS]`, which looked exactly like a false green
in `tools/test_runner.py`. It was not: `ftc_hotload` is sensitive to the
working directory, and the failing run had been launched from the project root
instead of `v16R1/src/ecosystem/mfs`. Run from the correct cwd it passes
deterministically (3/3). The runner was correct; the ad-hoc invocation was
wrong. The genuine (much smaller) weakness is that `ftc_hotload` prints
`[FAIL] ftc_hotload (failures=N)` with no reason, so a genuine failure of that
case is hard to diagnose — worth improving, but it is a diagnostics gap, not a
masked failure.

### MFS-H5-2026-09-29 — Intake roller had two actuators and could not be stopped — FIXED

**Symptom.** The intake could not be switched off. The 600–1200 RPM speed
slider had no effect, and the momentary reverse (B while held) did nothing.

**Root cause.** Two actuators on one joint, neither wired to the intake state:

1. A revolute joint motor, enabled once in `mfs_module_1_intake_create()` with
   `intake_speed_rpm`, and **never touched again** — permanently on at the
   creation-time speed.
2. A P-control in `mfs_module_1_intake_step()` applying torque straight to the
   roller body. This one *did* correctly target 0 when `intake_active` was
   false — and was simply overruled by the joint motor still driving at full
   speed.

So the P-control was not wrong, it was outvoted. The speed slider never
reached the motor because the motor's target was frozen at creation, and
`intake_power` was written in two places and read by **nothing at all** —
verifiably dead code.

**Fix.** One actuator: the joint motor, re-driven from state every tick
(0 when inactive, `intake_speed_rpm` when active, negated when
`intake_power < 0`). The P-control is removed rather than kept alongside it —
two controllers on one joint was the defect, not redundancy, and the joint
motor is the correct one because it is solved inside the constraint system
(so it cannot fight the joint) and honours `motor_max_torque`. The motor is
kept `enabled` at target 0 on purpose: that is what actually brakes the roller
to rest rather than leaving it coasting.

**Verification — the test whose absence let this survive.** `mfs_t_intake_stop`
is registered and **gated** (MFS is 10/10, was 9/9). Measured, same binary,
only the fix toggled:

| phase | pre-fix | post-fix |
|---|---|---|
| intake ON | 62.848 rad/s | 62.848 rad/s |
| intake OFF | **62.532 rad/s** (does not stop) | **0.004 rad/s** |
| momentary reverse | **+61.371 rad/s** (never reverses) | **−59.495 rad/s** |

Both assertions fail on the pre-fix code and pass on the fixed code, so this
is a real regression guard and not a test written to agree with whatever the
code happened to do. Full profile 206/206, ASan/UBSan green.

### MFS-H6-2026-09-29 — Flywheel spun about an axis perpendicular to its own symmetry axis — FIXED

**Symptom.** The 35° shooter launch was unreachable by construction.

**Root cause — three spin axes, none of them agreeing.**

1. The engine defines a cylinder's symmetry axis as `cached_axes[0]`, i.e. the
   body's **local X**. The flywheel was created unrotated, so its symmetry axis
   started along the chassis X.
2. The "angle it up by 35 degrees" step rotated the body about **X** — the very
   axis that rotation leaves invariant. So the symmetry axis never moved at
   all. That step was a no-op on the quantity it was supposed to change.
3. The revolute joint was built about chassis `(0,1,0)`, and the spin-up torque
   is applied about `(0, cos35, sin35)`.

So a **thin disc was being driven to spin about an axis lying entirely in its
own plane**. That is a tumble, not a flywheel: the rim speed at the contact
patch is not the tangential speed a flywheel imparts, and the launch angle is
whatever the geometry says — measured, 90° (a flat horizontal disc), not 35°.

**Fix.** Make all three the same axis. Rim velocity is perpendicular to the
symmetry axis, so for a 35° launch the symmetry axis must be
`(0, cos35, sin35)` in chassis coordinates. The disc is oriented by a 90°
rotation about `(0, −sin35, cos35)`, which maps its local X onto that axis,
and the joint is built on the same axis.

**Verification — `mfs_t_shooter_axis`, registered and gated** (MFS 11/11).
It asserts the axes *agree* rather than asserting a spin rate, because the
geometric defect is the thing that is wrong and a rate symptom depends on how
long you wait. Same binary, only the fix toggled:

| measurement | pre-fix | post-fix |
|---|---|---|
| \|disc · joint\| | **0.0000** (perpendicular) | **1.0000** |
| \|disc · torque\| | **0.0000** | **1.0000** |
| launch angle above horizontal | **90.00°** | **35.00°** |

All three assertions fail pre-fix and pass post-fix. Full profile 206/206,
suite 34/34, ASan/UBSan green.

### MFS-H7-2026-09-29 — Fired balls carried no spin, so the Magnus model was unreachable — FIXED

**Symptom.** Balls left the shooter with zero spin. The Magnus lift in
`mfs_module_1_ball_physics_step()` was therefore dead code: it is gated on
`spin_rate > 10.0` rad/s, and nothing in the game could ever put a ball above
that. The only way a ball could spin at all was being clipped off-centre by the
contact solver, which is not a shooter.

**Root cause.** The launch block transferred **linear velocity only**. It
computed `surface_vel = omega_flywheel x r`, used its *direction* for the
launch force and its *magnitude* for the speed, and never wrote
`ball->angular_velocity` at all. The transfer model was half-implemented: the
surface velocity of a contact point implies a spin on the driven body, and that
consequence was dropped.

**Fix.** A ball driven by a flywheel is spun by contact friction until its own
contact point matches the flywheel surface. Using the same `omega x r = v`
convention the flywheel itself uses:

    omega_ball = v_surface / r_ball

so the smaller ball spins *faster* than the surface speed alone implies — which
is the point of a flywheel. A 50 mm flywheel at 4000 rpm (20.9 m/s surface)
hands a 24 mm ball roughly 870 rad/s. Applied with the same 80% transfer as
the linear term so the two stay self-consistent.

**Honest limitation.** This is a contact-model approximation, not a friction
solve. It does not resolve slip, so it cannot express "this ball skids instead
of rolling", and it will over-spin a ball that is barely touching. It is
strictly an improvement on the prior state, where the spin channel was never
written at all.

**Verification — `mfs_t_ball_spin`, registered and gated** (MFS 12/12):

| measurement | pre-fix | post-fix |
|---|---|---|
| fired ball \|v\| | 14.967 m/s | 14.967 m/s |
| fired ball \|omega\| | **0.0 rad/s** | **742.1 rad/s** |

The spin was *exactly* zero before, which is the signature of an unwritten
channel rather than a weak one. The flywheel in the same run reached 3957 rpm
against a 4000 rpm target, so the launch had real surface speed to transfer and
the fix is genuinely using it. Full profile 206/206, suite 34/34,
ASan/UBSan green.

### MOTOR-II-2026-09-29 — Delivered-torque accounting: real gain, but coupled to the odometry model — NOT LANDED

Re-attempted 2026-09-29 now that the gated stall test exists. **Result: it is
worth doing, and it cannot be done alone.** Not landed; this records the
measurement so the next attempt does not have to rediscover it.

**The change.** The observer compared `I_axle * alpha` against the motor's
*commanded* torque, but `tau_exp_prev` includes whatever went into accelerating
the rotor. That torque never reaches the wheel, so the difference was being
misread as external load. The fix reflects the rotor into the inertia the
estimator sees:

    I_total = I_axle + J_rotor * gear_ratio^2

**Measured, same binary, only this changed:**

| metric | baseline | with reflected rotor |
|---|---|---|
| stall open loop | 3.6509 N.m (-2.03%) | 3.6509 N.m (-2.03%) — **unchanged** |
| stall closed loop | 3.1279 N.m (-16.06%) | 3.1279 N.m (-16.06%) — **unchanged** |
| strafe, physics | 0.8739 m | **0.9727 m** (+11%) |
| strafe, odometry | 1.1202 m | **2.1371 m** (+91%) |
| odometry distance error | 9.0% | 8.8% |
| suite | 12/12 | **11/12** |

**Two things worth recording.**

1. *The stall gate did its job.* The reason this change was reverted in the
   first place was that it dragged the stall endpoint from 3.73 N.m to 2.21
   N.m with no test to catch it. This time the endpoint was **byte-identical**
   in both phases. The reflected-inertia correction is orthogonal to the stall
   fixed point — at a locked rotor `alpha == 0`, so the extra inertia term
   vanishes. The original regression must have come from a different (and now
   superseded) form of the change, not from this one.

2. *Physics improved, odometry broke.* Real chassis strafe transmit went up
   11%, which is the point. But the encoder-based odometry went up 91%, so it
   now over-reports by 2.2x against what the chassis actually does, and the
   odometry test correctly goes red. The wheels are slipping more (more torque
   available, same traction limit), and the odometry model has no slip term, so
   it counts rotation the chassis never converts into travel.

**Why not landed anyway.** A red test is a truthful signal that a change is
incomplete, and a half-landed change here would make the drivetrain *report*
worse than it *behaves* — the odometry is what a driver trusts. The correct
landing unit is delivered-torque **plus** a slip term in the odometry model,
then the lateral traction-behavior retune on top. Doing it in the other order is what
produced the original revert.

**Open question for whoever picks this up.** `J_rotor = 3.0e-6 kg.m^2` at the
motor shaft is a representative FTC-class brushless figure and a MODELLING
CHOICE, not a spec value — no preset carries rotor-inertia data. The shape of
the correction is right; the magnitude is order-of-magnitude only. Sizing it
per-SKU would need vendor data that is not in the tree.

### CONFIG-2026-09-29 — THE BIG ONE: the MPE test suite never loaded the config

**`g_cfg` is a plain global, so the C runtime zero-initialises it. Nothing in
`tests/mpe_suite_main.c` ever called `mpe_config_init()`.** The whole MPE suite
had been validating physics against an all-zero configuration:

| field | suite was using | real default |
|---|---|---|
| `solver_iterations` | **0** | 64 |
| `solver.bias_factor` | **0** | 0.1 |
| `solver.penetration_slop` | **0** | 0.01 |
| `body_defaults.*_restitution` | **0** | 0.5 |
| `body_defaults.*_fric_s` | **0** | 0.3 |
| `world.gravity` | 0 | −9.81 |
| `timestep.max_substeps` | 0 | 5 |

So the sequential-impulse solver ran **zero iterations**, with **no Baumgarte
positional bias** and **no penetration slop**, on bodies with no restitution and
no grip. Every physics result this suite produced — including the revolute
matrix, the manifold-reduction change, the torque-free angular-momentum work,
the cylinder/sphere inside normal — was measured on a solver that was not
solving.

**Why nobody spotted it.** The shipped game is fine: `root_gtk.c` calls
`mpe_config_init()` (twice), as do `headless_main.c` and `tui/tui_main.c`. The
MFS harness calls it in `mfs_test_world()`. Some individual MPE test *files*
call it too. `mpe_suite_main.c` was the single path that did not, so the game
looked configured and the suite looked tested.

The clue was already in the tree, written by this same session's drag fix, in
`core/physics_world.c`:

> "...a perfectly reachable state, since a world initialised **before
> `mpe_config_init()` runs sees a zeroed g_cfg**..."

That comment was describing *this suite*, permanently. Nobody connected the two.

**It also resolves DEEP-2026-09-29.** The "unexplained 0.2–0.3 m residual" in
enclosed-sphere ejection was measured under the zeroed config. With the real
config loaded, all four sub-cases eject correctly and the residual disappears
(case 1 clears by 0.50 m, case 2 by 0.17 m, case 3 lands at 0.0100 m — which is
*exactly* the real `penetration_slop`, i.e. resolved). The mechanism I could not
establish did not need establishing: the solver simply had bias 0 and slop 0, so
it had no positional recovery to give.

**A second bug was hiding behind the first.** The residual assertion used
`pen = RS - min(axial_clear, radial_clear)`, which is only meaningful while the
sphere *centre* is inside the cylinder. Once ejected clear it reports a large
positive "overlap" for a sphere sitting well outside — so a fully-resolved
ejection (measured radial 2.44 against a radius-2.0 cylinder) was being
reported as a 0.94 m overlap. Replaced with the real signed distance to a solid
cylinder, which is negative inside, zero on the surface and positive outside,
so ejection and approach use one expression.

**Impact: 34/34 before and after, and that is the point.** The suite was green
either way, so no gate caught this. It was found by going looking for the class
of defect that had dominated this whole session — *a value that is set but never
wired to the thing that consumes it* — applied to the config instead of to a
joint motor or an intake flag.

**Lesson worth keeping.** `mpe_test_begin()` saves and restores `g_cfg` but
never *initialises* it. Any harness that saves-and-restores state should also
establish the state, or it will faithfully preserve whatever garbage it
inherited. MFS got this right by accident (`mfs_test_world()` calls
`mpe_config_init()`); the MPE harness never did.

### DEEP-2026-09-29 — Enclosed-sphere ejection: what is actually true, and what is still open

The long-standing "1 of 4 sub-cases unresolved" note was a **test fixture bug**
and has been retracted: the test spawned the cylinder at y=0 with half-length 1,
i.e. 1 m *inside* the world's y>=0 boundary, so the boundary position clamp
fought the contact normal every tick. With the cylinder clear of the floor, all
four sub-cases eject the sphere in the right direction. Two related test bugs
were fixed alongside it: the penetration formula was radial-only (wrong for a
sphere near a cap, where the minimum clearance is axial and the radial term is
~0, so it reported 2.0 m for a 0.7 m overlap), and the engine's own `pen` is
`min_clear + r_s` (conservative, not geometric overlap).

**What was measured, and what remains open.**

An isolated harness — cylinder clear of the boundary, no floor, gravity 0 —
resolves **all four sub-cases fully**, and the result is **identical at 8, 16,
32, 64 and 128 solver iterations**. So this is emphatically *not* an
iteration-count limitation, and the depenetration route itself is sound.

The canonical suite world still shows a **0.2–0.3 m residual** after the same
120 steps. So the residual is real for *that* world and the two differ. An
attempt to close the gap by pinning the config before world creation made things
strictly worse (8 checks failed instead of 0): `mpe_config_init()` resets
suite-wide defaults the test was implicitly relying on, so that hypothesis was
wrong and was reverted rather than left half-applied.

**RESOLVED — see CONFIG-2026-09-29.** The "unexplained residual" was this
suite running with `bias_factor = 0` and `penetration_slop = 0`: a solver with no
positional recovery at all. It is not a depenetration limitation and never was.
All four sub-cases now gate on full resolution against the engine's real
`penetration_slop`.

### META-ROTATION-2026-09-29 — EXONERATED 2026-10-01: the fixture was the bug, not sphere-sphere contact

Found by a new metamorphic test, MISDIAGNOSED twice, closed on the third probe.

**The test.** Rotate an entire initial condition by R, simulate, rotate the
result back by R; you must get the unrotated run's answer. This holds for any
correct engine regardless of what it computes, so it has no golden number to
be wrong in the same way as the code.

**Bisected** with a standalone probe, same build flags:

| probe | max abs position divergence |
|---|---|
| free flight, 1 sphere, no floor | **0.000000e+00** — exact |
| drop onto floor, 1 sphere | **1.49e-08 m** — float noise |
| head-on **sphere-sphere** pair, no floor | **1.195e+00 m** — BROKEN |

Integration is exactly equivariant and the floor contact path is equivariant to
float precision. The defect is specific to **sphere-sphere contact**.

**Mechanism, instrumented per tick.** The spheres do collide and do bounce apart
in both worlds (separation 0.563 m → 1.0 m → 3.2 m in the unrotated run, which
is correct). But `has_contact` reads **0** in the unrotated world and stays
**2** in the rotated world all the way to tick 150 — when the spheres are
**2.59 m apart** and cannot possibly be touching. The rotated run is still being
fed a contact, so impulses keep being applied to a separated pair. That is the
whole of the 0.98 m/s vs 0.82 m/s separation-rate difference measured.

**What to chase:** nothing — see 2026-10-01 verdict below. The tight 1e-4 m
gate stays as a dormant tripwire.

**Verdict 2026-10-01: ENGINE EXONERATED.** Per-tick reprobe killed the stale
theory: `has_contact` resets every tick in the step path, and positions
agree to ~1e-7 THROUGH the bounce (ticks 0–9). Divergence starts at tick 10
as a positional-only shove (mm/tick, no velocity change, no contact flag) in
the rotated world only — the depenetration floor pass and CCD floor sweep
acting on a B-frame trajectory that crosses y=0, i.e. a phantom floor the
solver floor never ordered. But that is honest backstop design (boundary box
min-y=0 exists in the step path), and it exposes the real error: the probe
demanded equivariance under an ARBITRARY rotation while the environment (y=0
backstop + box) is only yaw-symmetric. R^-1 Phi(R x) = Phi(x) is untestable
outside the environment's symmetry group. Fixture fixed (floorless, yaw-only
0.9 rad about +Y): **5.44e-07 m / 1.45e-07 m/s over 150 ticks with a real
bounce. PASS.** The XFAIL text is kept dormant; if it ever fires, suspect the
environment first, the dynamics second.

Reported as a loud `[XFAIL][META-ROTATION]`; the suite surfaces it on every run.

**Two false alarms I caused first, recorded so nobody repeats them:**

1. I assumed `vector4` was `{x,y,z,w}`. It is declared **scalar-first**:
   `typedef struct { float w, x, y, z; } vector4;` (math3d.h). So a
   positional conjugate initializer builds components rotated by one slot, not
   the conjugate of anything, and produced a 4 METRE "equivariance failure".
   The engine was exact — a 90° rotation about Z maps X→Y and Y→−X to full
   float precision. The test now uses named fields.
2. I rotated *every* body including the floor box, so the rotated run had a
   **tilted floor** — a different problem, not a test of equivariance. The
   rotation helper now takes the first dynamic index and rotates only that
   range; a mass-0 body is not necessarily flagged `static_state`, so filtering
   on that flag was also wrong.

Both were my test's fault. I checked the engine's quaternion math directly
before believing either, which is the only reason they did not become false
findings about the engine.

### SLEEP-H1-2026-09-29 — EXONERATED 2026-10-01: normal pre-sleep rest, wrong test expectation

Found while building the regime matrix, and deliberately left unresolved rather
than shipped as a test.

A ball launched at 3 m/s with sleep **enabled**, under the `heavy` regime
(gravity ×3), reported after 0.5 s: `|v| = 0.0000 m/s`, position back at
exactly its spawn height, distance travelled `0.0000 m`, and
`is_sleeping = FALSE`. So it was frozen without being asleep. The same test
passes in `default`, `light`, `brittle` and `sticky`.

This is a *different signal* from a sleep-threshold problem and it is not
explained. A related test (`mpe_t_meta_sleep`) was written, failed to converge
on its second arm (a cube dropped on the static plane still read 0.817 m/s after
10 simulated seconds, so "settles" was not a property the engine exhibited), and
was **withdrawn** rather than shipped red or green for a reason nobody could
state. `meta_sleep` is deliberately absent from the registry; the reasoning is
preserved as a comment in `tests/mpe_suite_d.c`.

For whoever picks this up: the first question is whether a non-sleeping body can
be frozen at all, or whether the regime is corrupting velocity some other way.

**Verdict 2026-10-01: ENGINE EXONERATED — no frozen body exists.** Reproduced
the exact signature under heavy (vertical 3 m/s pop from rest on a slab:
|v| = 0.0000 at spawn height, 0.0000 travelled, is_sleeping FALSE at 0.5 s)
with per-tick instruments: the ball settles at ~0.33 s, the sleep timer reads
0.20 against a 0.5 s duration at the 0.5 s sample, and it falls lawfully
asleep at ~0.83 s. The engine was mid-countdown, not stuck. The withdrawn
expectation (moving XOR asleep) missed the legitimate third state — settled
with timer pending — which is correct behavior, not a freeze. Locked with the
committed `sleep_settle` gate (moves → settles → sleeps-iff-enabled, all five
regimes); the direction-B companion (cube allegedly unsettled at 10 s) also
settles and sleeps normally today.

### MOUSELOOK-2026-09-29 — "Flick right/down locks, left/up does not" — FIXED (plumbing), and the convention was never wrong

User report after the relative-pointer fix landed: flicking the mouse or
trackpad **right or down** locked properly; **left and up** did not.

**The sign convention was correct.** Verified all four directions plus the four
diagonals: Wayland is +x right / +y DOWN, the camera consumes +x right / +y UP,
so x passes through and y is negated, and that is what the code does. The
asymmetry was not in the convention.

**What was actually wrong — three defects in `on_mouse_movements()`, all of
which lose motion in a directional way:**

1. **FALL-THROUGH (the likely primary cause).** When the relative pointer was
   live but no new relative event had been dispatched yet,
   `mouse_lock_take_relative_delta()` returned 0 and the handler fell straight
   into the ABSOLUTE path. With a live relative pointer the cursor is
   *unconstrained* — nothing stops it travelling — so `x - last_x` there is not
   "how far the hand moved", it is merely where the compositor left the arrow.
   That is direction-dependent in exactly the reported way: flicking toward an
   edge **pins** the cursor, which *stops* absolute events from contaminating
   the signal, so that direction works; flicking back **un-pins** it, absolute
   events resume, and they overwrite the relative signal. The working direction
   was working by accident.
   Fix: `mouse_lock_relative_active()` gates the absolute path off outright
   while a real relative lock is attached. Mixing the two sources is the entire
   hazard the relative pointer exists to remove.

2. **OVERWRITE INSTEAD OF ACCUMULATE.** Both paths did
   `mouse_delta_x = ...`. The camera consumes the delta once per frame, but GTK
   can deliver several motion events before then, so every event but the last
   was silently discarded — a fast flick lost most of its magnitude and a slow
   one lost all of it. Now `+=`.

3. `last_x/last_y = -1` after a relative event forced a re-anchor on the next
   absolute event — pointless once (1) disables that path, and one more way for
   the two sources to interleave.

**Testability, which is the real lesson.** The convention was inlined in a GTK
handler, so the one piece of mouse-look logic that can be wrong in a
*directional* way could only be checked with a live compositor and a physical
mouse — which is why this was reported by hand and not caught. It is now a pure
function, `mpe_mouse_relative_to_camera()`, in `ui_input/mouse_look.h`, with no
GTK and no engine dependency, asserted by the new `mpe_t_mouse_look_axes` from
the headless suite: all four directions, all four diagonals, magnitude
preservation, and the accumulation property from (2).

**Two of my own test bugs, recorded because the test caught both immediately:**

* The function's comment said it returned the magnitude while it returned
  `dx^2+dy^2`. The suite caught it on the first run. The contract now returns
  the true magnitude and says so.
* I asserted a flick of `(4,-2)` accumulated to `-10` in camera y, i.e. I had
  up/down backwards **in the test** while getting it right in the convention.
  Worth that it caught me: that confusion is the whole failure mode.

**Diagnostics added, for if it is still not right.** `mouse_lock_diagnostics()`
reports per-direction receive counts (`pos_x/neg_x/pos_y/neg_y`) and total
events, resettable per lock attempt. This separates the two possibilities that
look identical from the outside: *the compositor never delivered the event*
(counts asymmetric or zero) versus *we received it and went wrong* (counts
symmetric). That distinction is what this bug lacked and what made it
expensive.

### MOUSELOOK2-2026-09-29 — THE ACTUAL ROOT CAUSE: the GTK4 engine still hardcoded `GDK_BACKEND=x11`

Second user report after the first fix: **in a window nothing worked at all**
(mouse exits after a little movement); **fullscreen only partially worked**
(right/down fine, up/left not).

**Root cause, found in `root_gtk.c`:**

```c
g_setenv("GDK_BACKEND", "x11", TRUE);   /* <-- still there */
```

The GTK4 engine **never ran on native Wayland at all.** It went through
XWayland. The "force X11 because mouse lock is broken on Wayland" workaround
from the GTK3 era was carried across the port and never removed — and it
became the reason mouse lock could not be fixed, because **every Wayland-side
fix was dead code sitting behind it.** The relative-pointer protocol I
implemented, verified present on the compositor, was never being exercised.

This one line explains the entire reported behaviour precisely:

* **Windowed:** X11 re-centring only happens *on a motion event*, and motion
  events **stop once the cursor leaves the window**. So the warp never fires,
  the cursor leaves, and the camera freezes. Nothing is wrong with the warp; it
  cannot rescue a cursor that has already left. That is "the mouse exits after
  too much movement", verbatim.
* **Fullscreen:** the window covers the whole screen, so the cursor cannot leave
  and the warp keeps working. It degrades only at the screen edges, which is
  the residual up/left/right/down asymmetry.

**Fixes shipped together, because the first two were pointless without the
third:**

1. **Backend is no longer forced.** GDK chooses: native Wayland when
   `WAYLAND_DISPLAY` is set, X11 otherwise. Both paths are implemented, so
   neither is a fallback hack.
2. **`zwp_locked_pointer_v1` confinement added.** The relative pointer alone was
   never a lock — it supplies unbounded deltas but does **not** confine the
   cursor. That is exactly the windowed-mode failure: the cursor still leaves
   the window, and once outside, the compositor stops delivering. Locked-pointer
   is the confinement; relative-pointer is the input device. A first-person
   camera needs both.
3. **Globals bound once at startup** (`mouse_lock_init()`, called from
   `root_gtk.c`). The lazy bind needed a `wl_display_roundtrip()` from inside a
   GTK handler, which re-enters GDK's own event delivery — a classic
   works-first-click-then-behaves-differently hazard.

**Honest note on ordering.** I shipped the first Wayland fix, verified the
compositor advertises the protocol, and reported it as done. It could not have
worked, and neither could the second one, because a single `g_setenv` above
`gtk_init` made the entire Wayland path unreachable. I checked the compositor
and the protocol and never checked which backend the binary was actually
requesting. That is the same failure mode as the intake flag and the config:
**verify the thing is connected, not that the thing exists.**

`mouse_lock_confined()` and `mouse_lock_relative_active()` are reported
separately because they are different capabilities and can fail independently.

### SCENEORDER-2026-09-29 — THE GAME WAS RUNNING WITH ZERO-FRICTION, ZERO-RESTITUTION OBJECTS — FIXED

The user's framing was the key: *"if the physics math tests all show correct,
then something is wrong with configuration of objects and settings."* They were
right, and the decisive clue was not numerical at all.

**The observation that identified it:** physics was **correct inside the F10
validation region and wrong everywhere outside it**. A spatial boundary drawn
around a *creation-time* difference. Runtime-spawned content (F5, F8, F10, and
everything the player spawns) is created after the config exists; default-scene
content was created before it.

**Root cause — the config did not exist when the scene was built.**

`root_gtk.c`, first entry point:

```
line 39   when_realised()  ->  scene_init_default()   <- spawns the whole default scene
line 63   app_activate()   ->  mpe_config_init()      <- 24 lines too late
line 65                     ->  mpe_config_load("status/engine.cfg")
line 71                     ->  physics_world_init(primary)
```

`g_cfg` is a plain global in `mpe_config_schema.c`, so the C runtime
zero-initialises it. Body materials are stamped from it **at construction time**
and `physics_world_init()` does **not** retro-fit them onto existing bodies:

```c
/* core/rigidbody.c */
rigid_body->restitution     = g_cfg.body_defaults.cube_restitution;  /* 0.0, not 0.5 */
rigid_body->friction_static = g_cfg.body_defaults.cube_fric_s;      /* 0.0, not 0.4 */
```

Measured, same process, either side of `mpe_config_init()`:

| | cube restitution | cube friction |
|---|---|---|
| before init | **0.000** | **0.000** |
| after init | 0.500 | 0.400 |

So **every object in the default scene was permanently built with no friction
and no restitution.**

**That accounts for all three reports, and specifically:**

* *"objects rotating endlessly / rolling endlessly like a cartoon character"* —
  zero friction means no tangential traction AND no spin-down torque. Nothing
  decelerates a zero-friction body. This is the clearest of the three.
* *"bounce can go from no bounce to massive bounce in an instant"* — a world
  containing a mix of zero-material default objects and correctly-material
  runtime objects produces contacts whose behaviour depends on **which two
  bodies** happen to touch, so restitution swings between dead and violent.
* *"F5 cubes phasing through each other"* — F5 sets its own friction (0.8/0.7),
  but the stack rests on the static plane and friction combines with `min()`,
  so the effective stack friction was very low and the stack squirted.

**Fix — make the ordering unobservable rather than merely corrected:**

1. `mpe_config_ensure_ready()` (config/mpe_config.c): idempotent init, plus
   `mpe_config_is_ready()`.
2. Called at the **choke point every body passes through** —
   `rigidbody_initialisation_cube/cylinder/sphere`. Belt.
3. Called at the top of `scene_init_default()` — the function that was actually
   called out of order. Braces.
4. `root_gtk.c` startup now configures first, explicitly, so the log is honest.
5. `mpe_config_force_unready_for_test()`: a test hook to reproduce the
   precondition.

**Why the suite could never have caught this on its own, and what changed.**
Every test calls `mpe_test_begin()`, which initialises the config — so the
ordering was always correct in CI and only wrong in the game. The regression
test therefore reproduces the *precondition* rather than the happy path: it
forces the config unready, then builds a body and requires live materials. My
first attempt at that test was decorative (it passed with the fix removed,
because the test harness had already initialised the config); I stripped the
guards and confirmed it now fails:

```
WITHOUT the fix:  cube friction_static=0.000 friction_kinetic=0.000 restitution=0.000
                  [FAIL] cube.friction_static > 0.0f
                  [FAIL] cube.friction_kinetic > 0.0f
                  [FAIL] mpe_config_is_ready()
                  [FAIL] cyl.friction_static > 0.0f
WITH the fix:     friction_static=0.400 friction_kinetic=0.300 restitution=0.500
```

That is the same failure mode as the dead `intake_power` flag, the frozen joint
motor, the never-initialised test config, and the forced `GDK_BACKEND=x11`:
**something that exists, is correct in isolation, and is never actually wired
to the thing that consumes it.** Five instances now. The pattern worth taking
away is not about this codebase -- it is that "it exists" and "it is connected"
are different claims, and only one of them was ever being checked.

Verification: 39/39 green in the suite, and in all five regimes; engine builds
with zero warnings. The three visual symptoms are the user's to confirm.

---

# DESPOT-2026-10-06 — audit of the yaw axis, and of the gate that hid it

Found by writing probes that test the claims instead of reading them. Every
number below was measured on this tree; nothing is inferred from algebra.

The headline: **the suite was 15/15 green with ASan+UBSan clean while the yaw
axis was wrong in two independent ways, and no test in the tree read
`odom_theta`, `odom_slip` or `clamp_events` at all.** That coverage hole is
the actual defect. The two bugs are now fixed and gated; one deeper frontier
is now open and ticketed.

## [YAW-ODOM-SIGN] Odometry heading had the OPPOSITE sign to the chassis (FIXED 2026-10-06)

`drivetrain_odometry_update` computed yaw from `(-wfl+wfr-wbl+wbr)` on both
drivetrains. That returns the opposite sign to the chassis' actual rotation
about +Y.

Measured with **two independent yaw measures that cannot both be wrong the
same way** — `atan2` off the chassis quaternion, and a running sum of
`chassis.angular_velocity.y * dt`, which never wraps — over windows short
enough that neither can alias:

| command | true (quat atan2) | true (Σ om_y·dt) | odom_theta | verdict |
|---|---|---|---|---|
| mecanum rotate +1 | −0.1850 rad | −0.1850 rad | **+0.1909 rad** | opposite sign |
| mecanum rotate −1 | +0.1855 rad | +0.1855 rad | **−0.1756 rad** | opposite sign |
| tank L+0.5 R−0.5 | +0.1293 rad | +0.1293 rad | **−0.3993 rad** | opposite sign |
| tank L−0.5 R+0.5 | −0.1273 rad | −0.1273 rad | **+0.3682 rad** | opposite sign |

The two truth measures agreed to four decimals every time. Flat-plane odometry
(x/z) was measured separately and is correct — only the heading combination
was wrong.

**Why it stayed invisible.** Two independent reasons, and either alone was
enough:

1. Nothing gated it. Grep for `odom_theta` across `tests/` returned
   *assertions*: zero. Every mecanum gate measured a planar magnitude on a
   single axis, and on a straight drive `odom_theta` never leaves 0 — so the
   planar path looked perfectly healthy.
2. `odom_theta` is also the **heading frame** that rotates every subsequent
   planar integration (`odom_x += v_lat·c + v_fwd·s`). A wrong-signed heading
   therefore mirrored the world axis for every lateral command issued after a
   turn. The suite only ever measured a strafe on a robot that had not turned,
   so this was never exercised either.

**Also fixed here:** the moment arm had been changed 0.44 → 0.45 on
2026-10-05, justified in-code with `CHASSIS_HALF_X = 0.225, CHASSIS_HALF_Z =
0.225`. Those are the chassis **collision box** half-extents and have nothing
to do with where the wheels are. The arm is the **wheel** track:
`WHEEL_OFFSET_X (0.24) + WHEEL_OFFSET_Z (0.20) = 0.44 m`. The original value
was right; the change was a 2.27% yaw-rate bias layered on the sign bug.
Reverted. `docs/MODELS.md` already said 0.44 throughout, so code and doc now
agree.

**Gate added:** `mfs_t_odometry_yaw` (tests/mfs_suite_a.c). It hard-gates the
**sign** on both drivetrains — convention-independent, battery-independent,
and simply wrong before. Verified as a real guard, not a rubber stamp: with
both original defects reintroduced it produces **4 failures**; with the fix it
produces **0**.

## [MEASURE-ALIAS] The only yaw measurement in the suite was aliasing (FIXED 2026-10-06)

`mfs_measure_rates` differenced two `atan2(quaternion)` values and wrapped the
delta into `[−π, π]`. `atan2` is only defined on `[−π, π]`, so **any real yaw
rate above π rad/s over the 60-tick window has that delta folded** to a small
number that looks like a perfectly plausible rate.

This is not a theoretical objection — it was actively hiding the sign bug.
At the rotate +1 window:

```
suite reported (wrapped)  : +0.6001 rad/s   <- what drive_directions gated on
TRUE unwrapped yaw rate  : -5.6831 rad/s
chassis.angular_velocity.y : -6.1332 rad/s  (no wrapping involved anywhere)
```

The fold **inverted the sign**, so gate 7 — *"rotate and its reverse must have
opposite yaw signs"*, the gate written specifically to catch rotate
directionality — passed on an artefact. It now prints the truth (`om=−5.6830`)
and still passes, but for the right reason.

Fixed by never forming a difference of wrapped angles: the measurement now
integrates `chassis.angular_velocity.y * dt`, which is continuous and cannot
alias. The steady-state window itself (the ~2 s spin-up allowance) was correct
and is kept — the docstring's warning about judging directionality on a
short-horizon average was right, and the measurement then violated it.

## [REGISTRY-SELF-DETACH] A module detaching itself from its own tick hung the dispatcher (FIXED 2026-10-06)

`mfs_internal.h` promises that callbacks run outside the lock precisely so
"module code may re-enter the registry". It did not honour that: a module
calling `mfs_internal_module_detach` on **its own name** from inside its own
`pre_step` drains on `in_flight > 0` — which is the caller's own reference — so
it waited on itself forever. Reproduced as a hard hang (exit 124 on a 10 s
timeout).

Not reachable from `ftc` or `module_1` as shipped, so this was latent rather
than live. Fixed by never draining on *our own* reference: the thread inside a
slot's callback records the request and returns `MFS_DET_OK`, and the
dispatcher performs the deferred detach once the callback has returned and
released the reference — so the state is still freed by the thread that owns
it, and the snapshot-then-invoke use-after-free guarantee is unchanged.

**Gate added:** `mfs_t_registry` (tests/mfs_suite_c.c), which also covers
per-world alias slots, attach/detach idempotence and unregister. This required
linking `mfs_internal.c` into the suite — **it had never been linked into the
suite at all**, so the file had zero test coverage and its defect was only
findable with a standalone probe.

## [MECANUM-PIVOT] Mecanum pivot yaw runs ~3.5x past the kinematic ceiling (RESOLVED 2026-12-21 — see resolution note at end of entry)

> DESPOT-2026-10-14 status note: the DRIVER-VISIBLE runaway is now bounded
> (yaw governor + active damper in `ftc_robot_update`, gamepad expo; sustained
> full rotate caps at -4.4 rock-steady vs -13.5 still creeping, gated by the
> new `yaw_stability`). Everything below stands UNCHANGED as the underlying
> defect analysis: the analytic path still has no longitudinal traction, the
> damping shortfall is still structural (plus a measured lift feedback), and
> the rejected patches below stay rejected. Stability control bounds the
> symptom; it does not fix the tire. Do not close this on the gate.
>
> DESPOT-2026-12-20 update: the universal 4.5 rad/s yaw-rate target sat
> ABOVE the 26.9:1 kinematic ceiling (2.65 rad/s), so sustained full
> rotate equilibrated at -5.08 rad/s (peak 5.74) with wheels near-zero
> spin — scrubbing, not rolling; odometry yaw reads ~1-4% of true. The
> target is now derived per preset from the motor's free_speed_rad_s x
> r/arm, capped by the universal 4.5 (robot.c
> `mfs_yaw_rate_target_max`, child + composite sites). Measured after:
> 26.9:1 peak 4.511 / end 4.323 (suite log, yaw_stability bands
> unchanged); 13.7:1 unchanged (its ~5.2 ceiling is above the universal
> cap). KP 6->12 measured -4.09 but cap-saturated (demand 17 > 12 N.m
> cap) — rejected, no authority to buy there. The tire defect is
> UNCHANGED: no roll-direction traction path exists in analytic mode,
> wheels still scrub at near-zero spin in a steady pivot, and
> `odometry_yaw` still prints [XFAIL][MECANUM-PIVOT] (98.8% over the
> 0.7 s window). Ticket stays OPEN; the torque-budget/roll-traction
> re-baseline below remains the actual fix.
>
> DESPOT-2026-12-20 root-cause experiments (per-tick probes of the
> sustained-rotate rig, shipped equilibrium -4.32 rad/s at 26.9:1):
> steady state motors deliver only ±0.09-0.27 N·m in a period-3 limit
> cycle with wheels at ~0 spin, while closure slip is dominated by the
> motor's own per-tick increment (dv_a_motor ±0.2-0.64 m/s flipping
> force sign tick-to-tick; mount slip along the roller axle is only
> -0.13 m/s). Falsified levers, all measured then reverted: per-wheel
> torque budget at the cone (motor torque never reaches the ~0.97 N·m
> budget — non-binding by 4x, the pre-governor prescription does not
> engage this regime); roll-direction closure independent (gains
> 0.1/0.2/0.4: pivot equilibrium -4.28/-4.27/-4.15, unmoved; strafe
> breaks by 0.4) and coupled 2x2 impulse solve (pivot -1.82 but strafe
> transmit collapses 0.99 m -> 0.13 m — the roll direction is the
> roller's free direction and must stay free); dv_a_motor inclusion
> factor beta 0/0.5 (pivot unmoved; strafe tracking breaks — inclusion
> is load-bearing there); explicit measured-speed motor path (-3.81,
> partial); observer frozen (-3.62, partial contributor). KP=0 control
> confirms the chiral loop DUMPS energy (runaway to -10.6 without it).
> Mechanism as measured: a motor-plan/closure/governor limit cycle
> (planned-speed implicit solve + observer + slew rectified through
> the closure) pumps yaw moment against the rate tracker; the
> equilibrium is robust to every tire-side lever tried. The remaining
> root fixes are the MOTOR-II planner rework (measured-speed current
> evaluation, stall-endpoint re-validation — the SKATE entry's landing
> unit) and/or a two-DOF wheel+roller analytic model, both full
> re-baseline tasks. Do not re-attempt the falsified levers above
> without new evidence.
>
> DESPOT-2026-12-21 RESOLUTION (regime-gated coupled closure): the
> scalar axle closure is kept byte-equivalent for translation-
> dominated commands and blends by commanded rotational dominance
> (mixer-inverse share) into the coupled 2-D impulse solve (axle+roll
> through the shared spin gate, elliptical cone) plus a viscous roll
> term (2.0 N*s/m, measured knee: 3+ re-raises equilibrium, 8
> oscillates). Yaw-rate target cap lowered 4.5 -> 3.2 (per-preset
> ceiling derivation unchanged). Measured on the odometry_yaw rig:
> window err 98.8% -> 15.3% (26.9:1) / 97.3% -> 19.9% (13.7:1);
> sustained yaw -4.32 -> -2.21 rad/s (peak 2.33, ceiling 2.65) and
> -4.70 -> -1.92 (peak 2.81); wheels roll at kinematic speeds in
> steady pivot instead of scrubbing at ~0. Strafe byte-preserved
> (Phase 2 identical numbers; gate w=0 there by construction);
> thermal_137 phase B byte-preserved (shipped cap assignment kept on
> the scalar path — a scale-multiply cap flipped the chaotic dyno).
> Hybrid components tried and dropped with data: roller-DOF state
> (roll force ~0.5 N, no-op), observer reaction feedforward (blinded
> haul-load booking; phase B regressed to net regen), intra-tick
> substepping (strafe tracking degraded 19% -> 45%), explicit motor
> path and velocity servo (see experiments above). `odometry_yaw`
> prints no XFAIL; the sign gate and tank 60% magnitude gate stand.
> Full suite 38/38. The elimination tables above remain the record of
> how the diagnosis was reached.
>
> DESPOT-2026-12-21 composite mirror: the same regime-gated coupled
> closure now runs in ftc_robot_drive_composite (robot.c, gain 1.0 —
> composite law carries no transmission gain). Composite pivot dyaw
> parity on composite_ab: -6.9010 -> -4.1845 (child -4.3341);
> straight/strafe/half-fwd byte-identical (gate w=0 there).
>
> DESPOT-2026-12-21 regression + restore: the MOTOR-III landing
> (9fb1e64) replaced robot.c with a sandbox copy built before this
> mirror landed, silently reverting it (composite pivot dyaw_int back
> to -6.9010 vs child -4.1331 after the child's banked-reference
> landing). Restored from 0fd0a36 and brought in line with the child's
> halved Ja blend (0.5*w_rot): composite pivot dyaw_int -4.1069 vs
> child -4.1331 on the rebuilt composite_ab probe; straight/strafe
> unchanged. Gate: composite_ab probe (measured, not gated) + MFS
> rack suite 38/38, MPE quick 137/137.

**Not fixed.** Recorded with its diagnosis because the obvious fixes make the
drivetrain worse, and that is worth more than a bad patch.

A full-power `rotate +1` on a level chassis does not converge to a steady
yaw rate. It accelerates indefinitely:

```
k= 120 (2 s)   true omega_y = −2.816 rad/s
k= 600 (10 s)  true omega_y = −8.760 rad/s
k=1200 (20 s)  true omega_y = −10.515 rad/s   (8.6 full turns in the first 10 s)
kinematic ceiling from wheel no-load speed = 23.35 * 0.05 / 0.44 = 2.654 rad/s
```

Final value is ~9–10 rad/s, about **3.5× what the wheels can physically
produce**, and the chassis stays level throughout (y ≈ 0.19) so it is not a
tumble. Reproduced on the 475 twin too, so it is pre-existing and not from
the 2026-10-05 midrefactor.

**Diagnosis — it is not the motor, and not `v_ref`.** Four hypotheses tested
and eliminated, so nobody repeats them:

| hypothesis | result |
|---|---|
| `MFS_MECANUM_ANALYTIC_VREF` (retired VREF slider; now one-tick Coulomb closure) too small | **flat.** 0.005→5.66, 0.05→5.84, 0.2→5.68 rad/s. Could not reach it. |
| the `r × F` reaction torque pumps the wheel | **no.** Removing it entirely made it *worse* (peak wheel 148 vs 61 rad/s). |
| wheels exceed no-load speed, so [MOTOR-III] drives it | **no.** Hard-clamping every wheel's spin to ±23.35 rad/s after each step still reached −9.3 rad/s. Not downstream of motor overspeed. |
| bound the reaction torque with the free-speed governor | **no effect at all** (bit-identical to baseline). |

**Actual cause.** In analytic mode the hub ships **zero friction** (0.0/0.0,
deliberately, so the analytic lateral force is the sole tangential model). So
the engine's contact solver contributes *no* tangential force, and the
drivetrain has **no longitudinal traction path whatsoever** — the analytic
lateral force is the only tangential channel. That force is a saturating law
(`|F| ≤ μN`, sign of contact slip) applied at the wheel, and its reaction
torque is a ±0.75 N·m hammer on a wheel whose inertia is 0.5·0.2·0.05² =
**2.5e-4 kg·m²** — about ±35 rad/s in a single tick. Observed: wheel spin
oscillating ±50 rad/s tick-to-tick while motor torque is correctly 0.000
(governor doing its job). The pivot excess and the wheel limit cycle are the
same instability seen from two ends.

**Why the obvious patch was rejected.** Gating the analytic force off once a
wheel passes its own no-load speed does bound the pivot (peak 9.19 → 3.54
rad/s) — but it **destroys the F1 strafe**, which is a hard-gated behaviour:
strafe dx collapses **2.3742 m → 0.3951 m** (−83%), because strafe wheels
legitimately peak at 49 rad/s. Gating on the existing traction scale instead
(`vcd` variant E) keeps strafe but still leaves the pivot above the ceiling.
Neither is shippable, and shipping either would trade a visible red frontier
for an invisible one on validated behaviour — the exact failure this ledger
exists to prevent.

**What it would actually take.** The proper fix is a per-wheel torque budget
capped at the contact cone, so the motor can never demand more than the ground
can transmit. That is the "next honest measurement, not yet taken" already
noted under [ABUSE-TILT], and the reason it was deferred is still correct:
it retunes all drive authority, and the surrounding gates are calibrated to
the current numbers. It needs its own task and a full re-baseline.

**How it is surfaced now instead of hidden.** The pivot is no longer masked by
an aliasing measurement: `drive_directions` prints the true `om=−5.6830`
instead of a folded `+0.6001`, and `odometry_yaw` emits
`[XFAIL][MECANUM-PIVOT]` with the percentage error whenever odometry yaw
disagrees with the chassis by more than 30%. Loud, ticketed, non-blocking —
the correct shape for a known-red frontier.


### External-authority verification of the two fixed items (2026-10-06)

**Where the sign bug actually came from.** The textbook mecanum forward
kinematics, for `l_x` = half wheelbase, `l_y` = half track, `r` = wheel radius,
is (identical in three independent published derivations):

```
v_lat = (-w_fl + w_fr + w_rl - w_rr) * r / 4
yaw   = (-w_fl + w_fr - w_rl + w_rr) * r / (4 * (l_x + l_y))
```

The shipped code used **exactly** that yaw combination -- and it was wrong, by
a sign, on both drivetrains. The textbook assumes a **right-handed** frame
(x forward, y left, z up). The engine's frame is **X = right, Y = up,
Z = forward**, and that triple is **LEFT-handed**: verified numerically against
an unambiguous ENU reference world, `X x Y = -Z`, at every heading (handedness
is a convention, not a pose property).

Under a handedness flip:

- **polar** vectors (v, F, r) map component-wise across unchanged;
- **axial** vectors (omega, tau) gain one extra minus sign.

That is the entire explanation, and it is why the two axes failed differently:

```
v_lat is POLAR -> keeps the textbook sign -> was always correct, never noticed
yaw   is AXIAL -> must be NEGATED         -> was silently inverted
```

So the correct shipped forms are both the negation of the textbook, which is
exactly what `drivetrain.c` now computes:

```
v_lat = ((wfl - wfr - wbl + wbr) * 0.25) * r        == -(textbook)
yaw   = (((wfl - wfr + wbl - wbr) * 0.25) * r) / 0.44 == -(textbook)
tank yaw = ((wl - wr) * r) / 0.48                     == -(textbook differential)
```

This is now asserted by `mfs_t_odometry_yaw`, which pins the handedness so that
anyone who ever corrects the frame to right-handed gets a failing gate telling
them to revisit both signs together.

**Published motor constants, checked against vendor sources.** Every preset's
endpoints reproduce **exactly** from its derived Kt/R/Kv (stall error and
no-load speed error 0.0000% on all 57; `R = V/I_stall` exact; the 12.8 V fresh-pack
speed ratio exact to 1e-6). Spot-checks against the manufacturers:

| preset | published | code | source |
|---|---|---|---|
| goBILDA 5203 26.9:1 | 223 RPM, 9.2 A stall, 38.0 kg.cm, 28 x 26.9 = 753.2 PPR output | 223, 9.2, 3.7265 N.m (= 38.0 x 0.0980665), 28 x 26.9 | goBILDA 5203 series sheet, SKU 5203-2402-0027 |
| REV Core Hex | 125 RPM, 3.2 N.m, 4.4 A, 72:1, 4 counts/motor-rev -> 288 at output | identical, base ppr 4 | REV-41-1300 datasheet + REV encoder docs |
| Pitsco TorqueNADO 60:1 | 100 RPM, 700 oz-in, 8.7 A, 1440 counts at 60:1 -> base 24 | 100, 4.9431 N.m, 8.7, base ppr 24 | Pitsco product + FTC motor reference |

Unit conversions re-derived: `1 kgf.cm = 0.01 * 9.80665 = 0.0980665 N.m`;
`1 ozf.in = 0.028349523125 kg * 9.80665 * 0.0254 m = 0.00706155 N.m`, so
233 oz-in = 1.64534 (table 1.6453, exact) and 700 oz-in = 4.94309 (table
4.9431, exact).

One published figure was **rejected as impossible**: a secondary FTC reference
lists TorqueNADO 40:1 stall as 594.7 oz-in. Ideal is `700 x 40/60 = 466.7
oz-in`, and a reducer cannot exceed its ideal output torque. The table's
ideal-derived 466 oz-in is correct and the external figure belongs to a
different product.

## [OPEN-LOOP-BALLISTICS] Open-loop lob scoring is build-sensitive (2026-10-12)

**Recorded as closed**: the fictional launch (see `intake.h`, `bucket_game`
gate) cannot be aimed open-loop with body confidence; every fixed
speed/elevation that worked to five decimals died to the *next* decimal on
rebuild (rim perches, CCD wall-face clamps, under/overshoots). Root causes
measured, in order of impact:

- **Billiard interference at the muzzle.** Loose balls helplessly scattered
  in the launch corridor get rear-ended by the fired ball in the first
  ticks: full muzzle speed at tick 0, then tempo-varying climb loss. Fixed
  by strafing clear before shooting (the gate does it; a live driver does
  it naturally).
- **CCD bubble eating muzzle speed.** The chassis conservative CCD bubble
  (~bounding R 0.33) swallowed 2–3 m/s on tick 0 when the launch started at
  the mouth (FWD ~0.34). Fixed by `INTAKE_MUZZLE_FWD` 0.48 (ahead of the
  chassis centre) + muzzle UP 0.12.
- **Pitch swinging the elevation.** Braking dips the nose several degrees;
  a chassis-frame elevation through `sin()` moved apex ±1 m run to run.
  Fixed by world-frame elevation with yaw-only forward.
- **A staged bucket eats the calibration shot.** The league's own geometry
  in the flight path is a test artefact, not physics.

Resolution: the gate is **self-calibrating** — shoot once, read the
rim-height crossing, move the bucket under it, shoot again. Deterministic
(same code twice → same flight) and robust to plant drift by construction.
Anyone re-tuning launch constants should change the gate's expectations
with them.

## [BIOBUZZ-LIMITS] Regulation-league honest boundaries (2026-10-13, OPEN by design)

The league (`submodules/biobuzz.c`) is regulation on every number the
manual states exactly, nominal where the manual is nominal, and loud about
the difference. Seven gates (`biobuzz_field/stage/tip/flower/table` +
`shoot_power`/`hive_shot`) pin the split: anchors asserted as spec,
repose/symmetry as self-consistency.

- **Aimed shots are required, not optional (2026-10-14).** The stock
  9 m/s 50° muzzle outranges the field and cannot place a ball in the
  1.5 m mouths from any legal spot at any power (proven by trajectory) —
  every such shot smacks frame or cell undersides. `ftc shoot [power]
  [elev]` + gamepad RT/right-Y give the angle and range regulation play
  needs (`hive_shot` gates a legal-spot entry); the predictor previews the
  last aimed shot.

- **Flower wall stations nominal.** The manual places 4 flowers "around
  the perimeter" with down-cells "pointing at" audience/far flowers; exact
  wall stations live in figures, not text. Built: 2 + 2 on audience/far
  walls at x=±36 in. If a figure-derived station contradicts this, move
  the four `fx/fz` constants (build + stage + score read the same
  anchors — single source).
- **Kinematic tip, not a damper solve.** The bi-stable pivot + damper is
  an event (weight ≥ 8.0 → mirrored re-pose + deterministic spill). Exact
  on the manual's stated thresholds, deterministic, edge-triggered; it is
  NOT a weight-vs-damper dynamics solve. A revolute-joint dynamic hive is
  the ticketed follow-up — do not mistake the event's cleanliness for it.
- **No match clock, no fouls.** LEAVE/PARK are live predicates; AUTO vs
  TELEOP labelling, G410 enforcement and fouls are human-ref territory.
  `biobuzz score` reports predicates + points, never a period verdict.
- **No AprilTag vision.** Tag cluster IDs (30–45) are recorded per cell
  for autonomy use; rendering has no decal system, so cells carry no
  visible tags. Do not write an autonomy gate against visible tags.
- **Tray staging neglects the tile step.** Alliance trays sit outside the
  walls at ground level; the 0.59 in tile step is not modelled (tray balls
  rest on the pad plane). Garden/loading/flower/cell staging is exact.
- **Orientation convention is ours.** −Z audience / +Z scoring / −X red /
  +X blue is documented nominal (manual figures ±1 in, not
  machine-readable). Mirroring the field (red/blue swapped) is a
  four-constant change; the gates assert internal consistency, so a mirror
  stays green.

## [YAW-HANDLING] No yaw saturation + lift feedback + linear sticks (CONTROLLED 2026-11-07)

Driver report: "like trying to control a Ferrari F14T — oversteer then
understeer all in one go, precarious." Measured, not vibes:

- **Runaway:** step rotate=1.0 climbs -0.64 → -6.25 rad/s over 4 s with no
  saturation in human timescales (20 s run: -13.5 still creeping). Wheels
  sit at free speed (~215 rpm) with ~zero motor torque while yaw keeps
  climbing — self-excited, not motor-driven.
- **Zero passive decay:** command dropped to 0.04 (no idle switch, no
  brake): -6.17 → -3.7 over 8 s. Release-to-zero stops dead in 20 ticks
  only via brake + idle tires — all active, nothing passive.
- **Lift feedback:** past ~3.5-4 rad/s the chassis rises ~1 cm (0.182 →
  0.192) and wheel clearance parks at the 1 cm analytic contact gate,
  flickering the only tangential force path on/off. Spin → lift → less
  damping → more spin. (At rest the robot sits touching, clearance ±0.000
  rock-steady — the hover is spin-induced.)
- **Cut chatter while steering:** traction scale bounces 0.15-0.89
  throughout (torque pulsing ≈ the surge cycle).
- **Non-monotone strafe:** 0.4→-0.48, 0.5→-0.36, 0.6→-0.26 m/s (regime
  jumping; untouched by this fix — deferred, see below).
- **Linear sticks:** full deflection = instant full rotate into the above.

**Bounded by (not fixed):** (1) yaw governor — delivered motor torque
scales 1.0→0.15 over yaw 3.0→4.5 rad/s, all wheels equally (mixer
directionality preserved); alone it only HALVED the growth rate (drive
persists through contact at 0.15x), (2) active yaw damper — pure
differential couple opposing spin, same deadband, unscaled authority
(the governor floor would neuter it; cone-safe ≤6.3 N/wheel), (3) gamepad
expo x^1.5 (UI-side only, endpoints preserved). Result: sustained full
rotate caps at -4.4 ±0.03 over 900+ ticks; release still snaps clean.
`yaw_stability` gates the cap (proven red pre-fix at 11.07/10.81).

**2026-11-07 update — rate target replaces the damper.** The damper above
was still too weak after the analytic-tire closure fix (measured sustained
rotate 7.1 → 8.0 rad/s and climbing: the wheels end up UNDER the yaw
demand, so the roller force feeds the spin instead of opposing it).
`ftc_robot_update` now recovers the driver's rotate component from the
wheel commands (exact mixer inverse), maps it to a ±4.5 rad/s target, and
applies a proportional (Kp 6.0, 12 N·m cap) mirrored differential torque
through the wheels — zero net planar force, cone-safe at ~0.625 N·m/wheel.
Mecanum only; tank keeps the legacy >3 rad/s damper so its calibrated
pivot baseline is unchanged. Measured at 26.9:1: peak 5.92 / settled 5.22
(was 8.03 and climbing); at the new 13.7:1 spawn default: peak 5.17 /
settled 4.75. Counter-steer crosses zero in ~0.7 s, and a translate-only
stick after a spin bleeds -4.7 → -0.3 rad/s in 2 s instead of preserving
the spin, so the driver no longer has to release every stick to recover.
`yaw_stability` now runs both presets.

**Deliberately NOT touched:** analytic lateral traction closure (binary lateral feel;
F2 margin thin), cut slam immediacy (debounce to 3 ticks broke
drive_directions cross-talk + heading hold — reverted with cause),
mixer rotate authority (structural gates pin it), strafe progression
(separate regime-jump defect, ticketed). The lift mechanism itself
(joint pump vs gyro ratchet) is un-instrumented — the governor keeps
drivers out of its regime; the physics stays open alongside
[MECANUM-PIVOT].

- **Re-measured 2026-11-09 ([AUDIT-2026-11-09] / [STALE-YAW-ARM] fix).**
  The audit found the controller's moment arm was a stale hardcoded 0.24
  against the current WHEEL_OFFSET_X 0.20 — it delivered 0.833× of the
  commanded moment (the 12 N·m cap actually delivered 10). With the arm
  now derived from the real stance, the numbers above re-measure to
  26.9:1 peak 5.717 / settled 5.097 and 13.7:1 peak 5.073 / settled
  4.703 — the controller with full authority converges to its 4.5 rad/s
  target with LESS overshoot (was 5.92/5.22 and 5.17/4.75). The 8.0/7.5
  yaw_stability bands keep their margin; the tank legacy damper keeps
  its tuned 0.24 literal (empirical gain, see robot.c) and the tank
  pivot baseline is untouched.

## [AIM-SOLVE-DOUBLE-STEP] The aim gate stepped the fleet twice and judged a game nobody plays (FIXED 2026-11-01)

The `aim_solve` gate was the one red gate shipped in v10S (32 total, 31
pass, both trees identical). The recorded symptom was a resting ball at
local `(0.000, 1.109, -0.841)` — on the hive roof, far outside the
`(0.211, 0.134)` mouth window. It was a test-recipe defect, not a shooter
or engine defect:

- **The loop stepped the fleet twice per tick.** `mfs_t_aim_solve` called
  `ftc_fleet_step_all (&w, mod, DT)` and then `physics_world_step (&w,
  DT)`; the world step dispatches every attached module's `pre_step`
  (`core/physics_world.c:1583`), and `ftc_module.c:44` wires that hook to
  the same `ftc_fleet_step_all`. The fleet — including both ball-aero
  passes at `ftc_fleet.c:1006-1007` — ran twice per tick. The live game
  attaches the fleet the same way and calls only `physics_world_step`, so
  it runs once; the aim march creates a fresh world with no module, so it
  runs once too.

- **Measured size of the extra pass.** A twin probe fired the same solved
  `(power 0.65, elevation 80°)` launch into the suite's loaded world and
  into a march-identical mirror world. Launch states were bit-identical
  (`v0=(0, 5.7611, 1.0158)`, spin `(-9.75, 0, 0)`), and the pre-step
  force matched exactly (`F=(0, -0.03841, -0.00677)`). After each
  `physics_world_step` the suite-world ball had lost an extra
  `-0.0508 m/s` along `v̂` — exactly `0.03841 N / 0.0126 kg × 1/60 s`,
  one more aero pass. The two arcs diverged at tick 1, mid-air. The
  doubled drag lowered the apex from 1.712 m to 1.549 m and pulled the
  descent in: the single-pass twin crossed the mouth plane at y=1.2715 on
  tick 54 and settled at `(-0.3279, 1.2447, -0.2082)` inside the cell,
  while the suite ball crossed the same plane at y=0.0355 on tick 75 — on
  the floor, short — and rested at `(-0.3239, 0.0355, -0.0649)`.

- **The fix is in the gate, not the module.** All three `aim_solve` loops
  (two 90-tick settles and the 300-tick flight) now call only
  `physics_world_step`, letting the attached module's `pre_step` drive the
  fleet once. The other 31 gates keep their recipes; their calibration is
  not ball-flight-sensitive and none of them was failing. No module,
  engine, or launch constant changed.

- **Verification (2026-11-01).** Unified suite 32 total, 32 pass, 0 fail;
  FTC gated pass=5 fail=0. `aim_solve` reports the resting ball at local
  `(-0.003, 0.134, -0.112)` against the `(0.211, 0.134)` window — inside
  the mouth with the intended 8 mm wall margin, and behind the mouth plane
  (`z=-0.112`). The march's 8-iteration predictor and the world's 128
  iterations agree for this shot, so the solver-iteration split was not
  the cause.

- **Lesson.** An attached module that already runs in `pre_step` must not
  be stepped explicitly in the same loop; attach-plus-explicit-step is a
  double step. The live game was always single-pass, so this gate was
  testing a different simulation than the one shipped.

## [AUDIT-2026-11-09] Full mathematical + programmatic audit after the faster-motor change (7 findings, ALL FIXED)

Trigger: the 26.9:1 → 13.7:1 default motor change (`14abe59`, 2026-11-08)
roughly doubled free speed (23.35 → 45.55 rad/s wheel, ~1.12 → ~2.28 m/s)
and halved stall torque (3.7265 → 1.8338 N·m). The audit re-derived every
live physics path and found **no conservation-law, force-law or kinematic
violation** in the engine or the motor model (motor endpoints and energy
consistency kt·η/ke = 0.757 < 1, traction-closure effective mass, mecanum
odometry arms lx+lz, mixer inverse exactness, chiral reaction
cancellation, torque-couple third law, battery sag/fuse/units, all 47
presets vs spec sheet to 4 decimals, drag/Magnus forms, per-pair CCD +
analytic floor CCD — a 2.28 m/s chassis at 36.7 mm/tick cannot tunnel
60 mm swept walls, and there is no velocity guillotine). Seven real
defects survived, all fixed same-day:

1. **[STALE-YAW-ARM]** `robot.c` hardcoded `MFS_YAW_MOMENT_ARM 0.24` —
   the pre-2026-10-12 wheel stance. The chiral torques become
   roll-direction contact forces whose yaw arm is the wheel x-offset
   only, so the yaw controller delivered 0.20/0.24 = **0.833×** of the
   commanded moment (the 12 N·m cap actually delivered 10). Fix: derive
   `MFS_YAW_MOMENT_ARM` from `WHEEL_OFFSET_X` (robot.h single source of
   truth). The legacy TANK damper's `0.24` is an empirically tuned gain,
   NOT the stance — kept verbatim, now with a comment saying so.
   Re-measured peaks DROPPED (full authority → less overshoot): 26.9
   5.717/5.097, 13.7 5.073/4.703 — see [YAW-HANDLING].
2. **[ENC-F32]** `drivetrain.c` computed revs/exact/q_angle in float32.
   Above 2²⁴ = 16.7M counts the float32 spacing exceeds one count, so
   the quantized angle jumped 2 counts in a tick (w_rad spikes ~10
   rad/s). Time-to-defect ~100 min at the 13.7's 45.5 rad/s (was ~195
   min at 26.9). Fix: `wheel_radians`/`wheel_radians_quant` are double
   in robot.h; all count math double (spacing < 1 count to 2⁵³); the
   INT_MAX ceiling hold and round-half-away-from-zero semantics kept.
3. **[BATT-NAN]** `battery_get_voltage` was the only one of the three
   battery entry points without a non-finite gate (NaN current → NaN
   sag → the `terminal < 0` clamp is FALSE for NaN → NaN bus voltage),
   and `battery_fuse_step`/`battery_drain` accepted NaN dt, which
   NaNed state and let the NEXT tick's isfinite-reset manufacture a
   full charge (snap to 1.0). Fix: voltage read treats non-finite
   current as 0 draw; the two mutators reject non-finite dt.
4. **[BUCKET-SCORE]** the arcade bucket's score band topped at rim
   +5 cm with no speed gate — a fast line drive clipping the band
   MID-AIR froze kinematic and scored without entering the mouth (more
   frequent at 2× speed). Fix: zone top = rim plane exactly. The
   regulation Biobuzz scorer was verified clean (mouth-entry counting,
   carried balls kinematic).
5. **[DOCS-DRIFT]** `KNOWN_FAILURES.md` opened with [CCD-OBSTACLE-MARGIN]
   "OPEN 14/17" though the per-pair fix shipped in `b8b95cc` (2026-10-25)
   and the suite has been green since; `TESTING.md` pointed readers to
   `[TANK-PIVOT-*]`/`[ODOMETRY-YAW]` sections that do not exist, said
   "25 gated" (32) and "Current status (2026-10-14): 29/30" (33/33).
   Fixed in place; dated history kept as-was.
6. **[THERMAL-137]** torque per amp halves at 13.7 (0.405 → 0.199
   N·m/A), so equal thrust draws 2.03× the current and makes ~4.1× the
   heat (P = I²R). Sustained hard driving now pins the 150 °C magnet
   ceiling and the +49% R derating bites back — load-bearing for the
   first time and completely ungated. Fix: new gated `thermal_137`
   (registry 32 → 33). Phase A (motor-level locked-rotor dyno, fixed
   12.8 V): ceiling at tick 803, current derates 9.20 → 6.58 A, torque
   to 1.312 N·m (71.5% of spec). Phase B (brake dyno: 50 N on the live
   chassis, full command, 600 ticks — a kinematic-chassis freeze was
   TRIED AND REJECTED: it reads as 100% slip to the burnout regulation,
   which cut torque to 1.16 A/wheel and measured the governor instead
   of the thermal path): 11.60 A total, bus 12.104 V (sag exactly
   12.8 − 11.60×0.06), fuse untripped, wheels 67.4 °C. The load was
   reduced from 60 N when the post-solve depenetration pass stopped
   applying an infinite floor regardless of `static_plane_enabled`;
   this fixture has its own finite slab, and 60 N against the slab
   alone trips the pack fuse.
7. **[INFORM-30]** driven wheels free-run 45.5 rad/s, above the
   `timestep.max_angular_speed` inform threshold default of 30 — healthy
   wheels flagged overspeed. Inform-only (nothing clamps;
   `long_run_validation.c` is the only consumer). Fix: schema default
   30 → 60 rad/s.

**Verification:** unified suite 33 total, 33 pass, 0 fail; FTC gated
pass=5 fail=0, info-diags 12; sanitizers clean. Yaw re-baselines quoted
above are from the same log.

## [COMPOSITE-PARITY] The MIG composite robot over-delivered drive force by up to +113% (FIXED 2026-12-14)

- **Was:** the WP5 composite robot (`mfs_robot_build_composite` +
  `ftc_robot_drive_composite`) and the body-based twin disagreed
  catastrophically on identical commands: straight +113%, pivot +47%
  displacement over the probe window. The composite path could not serve
  as a physics reference at all; every number it produced was inflated.
- **Root causes (four, compounding, all in
  `modules/ftc/submodules/robot.c`):**
  1. **Mis-authored wheel parts.** Wheel parts were authored with a
     45°-yawed disc orientation `{hsq,0,hsq,0}` while the revolute axles
     run along assembly X, and authored in assembly-local coordinates that
     `add_composite` then rebases to the COM — burying the COM at the
     origin and offsetting every downstream quantity read back from the
     engine. Wheels are now identity-oriented discs authored in world
     coordinates; wheel offsets are read back from the engine's
     COM-relative `composite_parts[].local_position` pool (single source
     of truth, no second copy of the geometry).
  2. **Motors were zeroed.** The composite builder never applied motor
     presets, so the drive tick commanded torque into zero-capability
     motors. `motor_preset_apply()` now runs in the builder.
  3. **Contact solver reads body-level friction.** Composite contacts
     take `min(a.body.friction, b.body.friction)` at the solver
     (`collision_solver.c:792`), not the per-part pool values. The
     composite body carried the default 0.4/0.3 against tire 0.9/0.7,
     so the robot crawled regardless of drive correctness. Builder now
     stamps the tire pair on the composite body (per-part pool kept in
     sync for per-part consumers).
  4. **Drive bypassed the traction pipeline.** The old tick pushed a
     bare torque/r impulse at the contact patch with no spin state, no
     observer, no traction cut, no slew — force with no physics behind
     it. The tick is now the child's exact per-wheel pipeline on an
     explicit spin state `composite_wheel_spin[]` (axle inertia
     `½·m·r² = 2.5e-4 kg·m²`): idle-tire hysteresis → `motor_observe` →
     traction cut (slam 4.0 / recover 2.0, 20-tick probe) →
     `motor_update`/`motor_update_load` → chiral yaw correction ×
     `yaw_gov` → 0.6 N·m/tick slew → free-speed diode → idle brake →
     floor-budget brake cap → mecanum impulse closure at the contact
     patch with `m_eff = 1/(1/m_share + r²·invI_spin)` → patch force
     reacts on the spin state → spin integrates with rolling resistance.
- **Tried and rejected:** a proj² variant of the impulse closure
  (`m_eff` with the projected lever arm squared) measured **+107%
  over-delivery** against the child twin — rejected; the child's exact
  `m_eff` formula is kept (documented at the call site).
- **Residual parity (A/B probe, 2026-12-14, composite vs body twin,
  same `drivetrain_update`):** straight +0.8%, pivot +4.1%,
  strafe −6.5%, half-forward −24.5%. The half-forward gap is a launch
  transient (bounded, decays over the window) and is documented in the
  tick header comment. `composite_ab`, `composite_odometry`,
  `composite_build`, `composite_toggle` all PASS.
- **Idle parity (measured 2026-12-14, pushed-idle probe matrix):** both
  twins idle as locked-wheel sliders. The earlier claim that a pushed
  child back-drives its idle wheels through engine friction is RETIRED
  as false — measured child hub spins stay 0.000 rad/s under 0.8 m/s
  shoves along BOTH the roll axis (coast 8.2 cm) and the axle axis
  (3.0 cm); engine hub friction never spins the wheels. The composite
  matches in kind (spin state contact-decoupled, half-stop idle brake,
  body friction 0.9/0.7): 4.0 cm on either axis. An idle back-drive
  closure was built and measured to roll the composite (94.9 cm shove
  coast, spins ±1.16 rad/s) and was REJECTED — the child does not roll
  at idle either, so back-driving breaks parity 12x instead of closing
  it. Residual gap: the composite stops ~2x faster at idle (4.0 vs 8.2
  cm roll-axis shove; 7.8 vs 16.2 cm drive-release coast) because the
  child's chassis weight reaches the floor through its revolute joints
  and underloads the hub contacts — a child-side modeling artifact,
  documented here rather than reproduced.
- **Per-part materials (fixed upstream 2026-12-14):** composite contacts
  used to read body-level friction only — per-part tire friction on a
  composite body was not expressible to the solver. The solver now
  consumes per-part materials through an emission-stamp design
  (`collision_mechanics.h` `contact_point_data.mu_static/mu_kinetic/
  e_restitution/has_material`): the two composite emission sites resolve
  each side (part pool for a composite side, the body's own fields
  otherwise), apply the solver's exact guards, and stamp the combined
  min; the friction sweep, the warm-start cone projection, the snapshot
  and the Poisson restitution read all consume the stamp when
  `has_material` is set. `has_material = 0` (every zero-initialized
  contact and every plain-pair path) keeps the legacy body-level read
  bit-identical. The builder's body-level pin to the tire values remains
  as the fallback for unstamped parts.
- **Verification:** MFS unified suite 38/38 (gated 5/0, 12 info-diags);
  engine quick profile 134/134, 0 blocking (2026-12-14). The standalone
  461-MFS mirror was rebuilt and re-run after the sync (same counts).
