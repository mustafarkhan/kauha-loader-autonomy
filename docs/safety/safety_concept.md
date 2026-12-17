# Safety concept

## 1. Architecture: two channels that do not share failure modes

| | Autonomy channel | Safety channel |
|---|---|---|
| Purpose | Productivity: plan, dig, load, avoid people early | Protection: stop before harm |
| Hardware | Jetson-class computer, lidar, radar, cameras, RTK GNSS | Safety PLC, safety scanners, two-channel speed sensor, safety GNSS, e-stops, relays |
| Software | Python/C++, learned components (bucket policy, person detector) | Deterministic logic, no learned components, certified toolchain |
| Failure response | Degrade (slow down), hold, ask the remote operator | Hardwired stop (brake, neutral, pilot cut-off) |

The split follows the EU Machinery Regulation (EU) 2023/1230, which applies
from 20 January 2027. Under it, safety components with self-evolving (learned)
behaviour need third-party conformity assessment (Annex I, Part A). Keeping
every safety function deterministic and outside the learned components keeps
the safety channel in the normal conformity route.

- The learned bucket policy and the person detector improve productivity
  and comfort. They are never relied on for protection.
- The autonomy channel slows down for people it sees. That reduces how often
  the safety channel has to act, but the safety channel never relies on it.
- The autonomy channel also limits its own speed so that mapped objects
  (stockpiles, the truck, walls) stay outside the field the PLC will select
  (AR-04). That removes most nuisance stops without touching the safety logic.

## 2. Hazards addressed and how

| Hazard | Primary measure | Supporting measures |
|---|---|---|
| Person struck while travelling | Speed-banded protective fields (SR-02), with the speed cap from the scanner range (SR-04) | Warning fields (SR-03), camera/lidar person slowdown, beacon and horn |
| Person struck while reversing | Rear fields (SR-02). Dig and dock sets are never used in reverse (SR-10). | Rear camera |
| Person in the pile face during digging | Dig zone is access-controlled. The front field is muted only inside the zone, at 1 m/s or less, for 25 s at most (SR-10). | Lidar/camera slowdown before entering the zone. Side fields stay active around the cab and articulation. |
| Person between the truck and the loader | Dock field covers the ground between the tyres and the truck side (SR-10). Dock zone speed cap 0.6 m/s. Truck cab-door interlock (SR-14). | Truck drivers stay in the cab (site rule). The demo scenario tests a driver who leaves the cab. |
| Person under the raised bucket, or between the front tyres and the bucket | Under-bucket fields and front-side fields while reversing, with the boom held on a stop; two-channel boom-angle sensor (SR-16) | Found by the adversarial search; regression scenario in `tests/adversary` |
| Crushing at the articulation joint; person beside the frames | Side fields on both frames while moving (SR-02). Teleop recovery from a side stop is refused while the contact band beside the frame is occupied (SR-12). | Site rule: no approach on foot in AUTO |
| Machine leaves the work area | Geofence on the independent safety position (SR-07) | Autonomy map |
| Autonomy computer fails or hangs | PLC watchdog (SR-06), gateway timeout | Hardwired stop path |
| Loss of remote supervision | Heartbeat monitor (SR-05) | Separate safety radio for the e-stop |
| Sensor fault (speed) | Two-channel plausibility (SR-08) | — |
| Corrupted, replayed or injected CAN frames | E2E counter + CRC with data ID; gateway timeouts | Gateway filters OEM messages (cybersecurity) |
| Winter braking | Winter stop budget lowers the speed cap (2.61 m/s) | Measured brake tests each season |

## 3. Residual risks to state openly

1. **Muting in the dig zone depends on an organisational measure.** People
   must be kept out of the dig zone. On site, back this with physical barriers
   or zone access control, for example tags or light curtains at zone entries.
2. **Scanner coverage close to the bucket** has a blind volume at ground level
   (see `docs/hardware/sensor_mounting.md`). It must be measured on the
   machine.
3. **A 4 m protective field caps speed at about 3 m/s, and needs safety radars
   to be watched at all.** The field is 4 m long from the bucket edge, which is
   8 m from the sensors. The scanners are rated to 4 m, so the far part relies on
   9 m safety radars whose use on a moving outdoor machine is not yet confirmed
   with a manufacturer (see the findings section). Without them the forward cap
   is about 0.3 m/s.
4. **Automatic restart after a field stop (SR-11)** is a site decision. The
   demo enables it after 3 s of clear fields. A conservative site can disable
   it, at the cost of more supervisor interventions.
5. **People under the raised bucket during the final approach to the truck (found by the twin).**
   - The dock field covers the ground between the front tyres and the truck side.
     A truck driver who steps out and stands beside the truck was under the raised
     bucket for 1–2 s before the dock field reached them.
   - Mitigated for the truck driver by SR-14: a cab-door switch on the truck, read
     through the bay's safety radio. With the door open the PLC refuses the dock
     field set (so the loader cannot get close) and stops a docking loader. The
     shift KPI `person_under_raised_bucket_moving_s` fell to zero in every run.
   - Still open for anyone else on foot in the dock zone. The zone is
     access-controlled like the dig zone. A downward-looking safety sensor on
     the boom would close it fully. It is listed as a candidate, not designed.
6. **Field geometry errors are easy to make and hard to see.** The twin found two:
   - fields built at one nominal articulation did not cover the full sector;
   - at standstill the rear field was placed at the bucket's reach instead of
     the counterweight, leaving 3.4 m behind the machine uncovered until it
     started moving.
   - the side fields covered only the front frame, so a person beside the rear
     frame was unprotected while the machine moved.
   All three are fixed and covered by tests. The lesson for the real machine is that
   every field set must be verified with a test body, not just reviewed.
8. **Teleop recovery beside the machine (found by the twin).** Recovery motion
   (SR-12) used to be allowed in either direction after a side-field stop. A
   person standing right beside the front frame was brushed by the bucket corner
   when the operator reversed, because the bucket is wider than the frame. Recovery
   is now refused while the contact band is occupied. Two dependencies remain:
   - a person 0.4–0.6 m out is outside the band, and recovery at 0.3 m/s past
     them relies on the operator watching the side cameras;
   - inside the dig zone, and the dock zone with the cab door closed, the band
     cannot block recovery, because the pile flank or the truck would block it for
     good (the twin showed this deadlock). There, protection rests on the zone
     access control, as for muting (item 1).
7. **Substantial modification.** Retrofitting autonomy to a machine already in
   service is very likely a substantial modification. Whoever does it takes on
   the manufacturer's obligations for the modified machine: conformity
   assessment, technical file, CE marking.

9. **Under-bucket coverage depends on the zones too.** Inside the dig zone the
   pile fills the under-bucket fields, and beside a docked truck the truck fills
   the far one. There the fields are not used, and the zone access control (A1)
   carries the risk. The adversarial search with the zone rules broken measures
   how much (`results/adversary_rules-broken.json`).
10. **Proofs cover the logic, not the requirements.** The z3 proofs show the
    PLC does what SR-01…SR-16 say (`verification.md`). Whether the requirements
    are enough is a different question. The adversarial search is the evidence
    for that, and it is only as good as its search space: one pedestrian,
    routes of two legs, dust. The search now also runs with two independent
    pedestrians and sparse radar faults (lost frames, low clutter), following
    adaptive stress testing (Koren et al. 2018). The first run, 400 episodes on
    the truck site with the rules kept, found 7 contacts in 118 valid episodes
    (`results/adversary_rules-kept_2walkers_faults.json`). One cause was in the
    twin and is fixed (finding 7). The other contacts happen during teleop
    recovery after radar false stops, with a walker following the machine
    closely, at 2-10 % lost radar frames; they are open. Two candidate causes,
    neither confirmed: the walker model skips a blocked person along the route
    (a known limit, see the results document), and recovery lets the machine
    back away from an occupied under-bucket field while that person follows it.
    Vehicles other than the truck are still not covered.
11. **A person lying on the ground is not detected by any rated sensor.** The
    scan plane is 0.5 m above the ground. Covered only by access control to the
    operating area (A1); see the findings section. In a haul-truck study the one
    blind-area fatality that reliable monitoring would not have prevented was a
    person lying under the machine (Ruff 2006), so this is the case that matters
    most. The radars' 20° beam reaches down to a lying person only beyond
    2.8 m at 0.8 m mounting height and 0.6 m at 0.4 m; with the rear radars at
    0.4 m a lying person is inside a beam over every forward field and at least
    58 % of every reversing field (`coverage.lying_person_coverage`, V-STD-08).
    Inside a beam is not the same as detected: no supplier rates a lying person.

## 4. Standards map

| Topic | Standard | Where it shows up here |
|---|---|---|
| Risk assessment | ISO 12100 | Section 2 (preliminary) |
| Safety-related control systems | ISO 13849-1/-2 | PL targets, Cat. 3 wiring, SR tests |
| Earth-moving machinery functional safety | ISO 19014-1…-4 | MPLr determination (to do), Annex H for wheel loaders |
| Autonomous earth-moving machinery | ISO 17757 | Mode management, remote supervision, site zoning |
| Remote operation | ISO 15817 | Teleop mode, supervisor reset, latency budget |
| Object detection systems | ISO 16001 | Field verification, person detection; radar zone mapping (V-STD-08) |
| Outdoor safety sensors | IEC TS 62998-1/-3 | Scanner and radar selection; radar response and environment (V-STD-09) |
| Machinery Regulation | (EU) 2023/1230 | Section 1, residual risk 5, cybersecurity in the gateway |

## Findings from external validation and what was done

Checks against standards and published attack classes (`docs/results/validation.md`)
found three limits the twin had not shown. Each now has a design decision.

1. **Sensor range (was a failure, now designed for).** The protective fields start at
   the bucket's front edge, but the sensors sit about 3 m behind it, so the longest
   field ends 8.1 m from them. An outdoor safety laser scanner is rated to 4 m.
   - Decision: three safety radars on each end (PL d, category 3 product class, rated
     to 9 m in a 40° sector and to 5 m in a 100° sector) watch the far part of the
     front and rear fields. The four scanners keep the near part and the side,
     contact and under-bucket fields, all within 4 m.
   - `kauha/safety/coverage.py` states each sensor's rated coverage and checks that
     every stopping field of every field set lies inside it. The twin now counts a
     return toward a stopping field only inside rated coverage, so a field outside
     it would fail the shifts and the search, not pass silently.
   - Fallback without the radars: about 0.3 m/s forward, because the scanners see
     less than 1 m beyond the bucket.
   - Still to confirm before purchase: the radar on a moving outdoor machine, its
     response time against the 0.10 s in the stop budget, and its PFHd. The radar is
     rated for detecting people, not the ISO 3691-4 test piece.
   - The 1:8 testbed is not affected (its scanner sits at the frame nose with a 3 m
     range against 0.5 m fields), so it cannot be used to argue this point.
2. **Person lying on the ground (accepted as a residual risk, number 11 above).** A
   horizontal scan plane at 0.5 m passes over the 70 mm lying test piece of
   ISO 3691-4. A plane at 70 mm is not usable on a loader: on gravel, ruts and
   ramps it would see the ground. ISO 3691-4 is written for driverless trucks on
   flat floors; ISO 17757, for autonomous earth-moving machines, relies on a
   controlled autonomous operating zone. The measure is therefore access control
   (A1). The autonomy side's 3D lidar and camera could see a person on the ground,
   but they are not safety rated and that case is not tested.
3. **Bus authentication (was a failure, now designed for).** CRC and alive counter
   detect faults, not attackers.
   - Decision: the bus is split. The PLC, its sensors and the gateway are on a
     safety segment inside the cabinet. The autonomy computer, remote gateway and
     zone source are on an open segment. A guard on the gateway controller forwards
     only four command frames from the open segment, and only with a valid
     authentication code (AES-128 CMAC, freshness counter, session key per power
     cycle). `kauha/can/guard.py`, `kauha/can/auth.py`, firmware port in
     `firmware/common`, requirement AR-06.
   - Not covered: a compromised autonomy computer holds its own key and can send any
     command; the PLC bounds that as before. Someone with a tool inside the cabinet
     is on the safety segment. Key handling is a commissioning procedure
     (`firmware/gateway/provision_keys.py`), not yet a managed process.
   - The stop never depended on the bus: relays cut the power. The remote e-stop
     stays hardwired through a rated radio receiver.
4. **Radar realism (found from published field studies, December 2026).** The first
   radar model was ideal: line-of-sight detection everywhere in the rated zone, no
   clutter, no lost frames, the scanners' response time. Field studies of radar on
   heavy machines say otherwise, and each point is now in the code.
   - *Near field.* A haul-truck radar set to ignore its own tyres missed people
     within about 3 m of the axle (Ruff 2006), and backup radars on trucks found a
     person close to the sensor in only 25-54 % of cells (Choe et al. 2014). Radars
     are credited only beyond `RADAR_MIN_RANGE` (0.5 m, planning value), and the
     fields stay covered with radars blind up to 3.98 m, because the scanners watch
     the near band (V-PUB-05).
   - *Response time.* The far part of each front and rear field is watched by the
     radars only, so the stop budget now uses the slower of scanner and radar
     (`StopBudget.radar_response_s`, 0.10 s as a requirement). A 0.5 s radar would
     drop the dry speed limit from 2.97 to 2.34 m/s, and with the 0.67 m of extra
     range loss measured in reversing tests to 1.97 m/s (V-PUB-06).
   - *Lying person.* With the rear radars at 0.4 m instead of 0.8 m, a lying person
     is inside a radar beam over at least 58 % of every reversing field instead of
     0 % of the slow ones (V-STD-08). This does not close residual risk 11.
   - *Clutter (open, V-PUB-07 fails).* Ruts, berms and rocks over about 0.3 m caused
     18 % of a haul-truck radar's alarms (Ruff 2006). Twelve such objects on the site,
     seen by the radars and passed over by the scanners' plane, plus 2 % lost radar
     frames, gave 241-472 false stops an hour and collapsed the shift to 0-24 t. In
     one of the three shifts a person entered a protective field while the machine
     moved, during the constant stop-and-recover cycling. Low clutter is therefore the radar's main availability
     risk. Ignoring returns below a height would also ignore a lying person, so the
     choice is between the radar's ground-clutter suppression (to be specified with
     the supplier and measured on the pilot site) and graded travel lanes kept free
     of objects over about 0.3 m as a site rule. Neither is decided.
5. **Late GNSS fixes broke localisation (fixed).** With a 1 s fix latency the EKF
   compared old fixes with the current pose, rejected them and kept re-initialising
   to stale positions: 2858 resets, 0.57 m RMS, 71 `localisation_lost` interventions
   and half the tonnes in one hour. The filter now keeps 5 s of estimates, matches
   each fix with the estimate at its measurement time (the receiver states the age)
   and shifts the stored history with every correction. Three 60-minute shifts with
   a 1 s delay: 0.04 m RMS, 196-223 t against 201-233 t without delay.
6. **A field stop that cannot clear asked nobody (fixed).** The delayed-GNSS shift
   also moved the scheduled radio-link loss into the dig face. After the link came
   back, the standstill set's side field held the pile flank, the stop could not
   clear, no assistance was requested and the machine stood for 48 minutes. The twin
   now asks the remote operator for teleop recovery when a field stop has not
   cleared for 60 s (`field_stop_not_clearing`); it happened 7 times in the three
   delayed shifts and each was recovered.
7. **A person against a scanner was invisible to the twin (fixed in the twin).**
   The two-walker search put a person 0.2 m from a front scanner. The ray model
   started every beam inside the person, found no hit, and the contact band read
   clear, so teleop recovery reversed past them. A real safety scanner reports a
   covered window as a fault and switches its outputs off; the twin now does the
   same (5 or more beams at about zero range), and a radar that loses three
   frames in a row reports a fault too. A lost single radar frame now holds the
   last frame instead of reading as empty.
