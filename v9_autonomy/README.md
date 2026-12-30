# Erebus 27 v9 autonomy

Load the repository's v9.json and upload robot0Controller.py. The controller needs NumPy and OpenCV (cv2) in Webots' Python environment. It uses seven infrared beams, a downward colour sensor, encoders, GPS, IMU and the two native 64 × 64 side cameras. No LiDAR or world data is used on the robot.

## Rebuild and verify

Run these commands from v9_autonomy with Python 3.10 or later.

```powershell
python build_controller.py
python -m unittest -v
python verify_matches.py
```

The build also installs the bundle in ../Erebus-27.0.0/game/controllers/robot0Controller/. The verifier uses WEBOTS_HOME or the default Windows Webots installation and the current generated v9 robot. It copies the game into a fresh temporary directory for each match, starts the actual Erebus supervisor in fast mode and records tracks, official events and map evaluation. The uploader, version check and recording UI are disabled. The verifier prints the log location. Pass world names as arguments to select individual matches.

The offline audit rasterizes walls, half walls, curved quadrants, rotated obstacles and holes at 1 mm and finds the connected region available to a 37 mm radius robot. A tile counts if that region enters at least 5 mm into it. Supervisor positions sampled every 0.2 s use the same margin. This estimates geometric access, including edge visits, and cannot guarantee wheel clearance, turning space or access to the tile centre. A black hole or a disconnected region is excluded. Map correctness is the supervisor's separate evaluation, which also covers features and wall details.

## Offset crossings and stall recovery

Controller dea8cf6 was tested in the actual Erebus 27 supervisor across all 13 public worlds. The comparison uses the preceding 13-map run (8015dd5). The first pass scored 4054.05 against 4006.79 but lost points on world1 and world4 during slow simulation. The table uses the last sequential repeats for world1, world4, NewPassages and D2R2 and first-pass results elsewhere. That combination totals 4092.54 points and 391 estimated tile entries against 384 previously, with 30 rings, 31 faces, no recorded misidentifications and zero relocations. All submitted their map and exited successfully. Seven returned home.

| World | Tiles before -> after / estimated | Checkpoints | Points before -> after | Battery left | Correct map | Home |
| --- | --- | --- | --- | --- | --- | --- |
| 2027_d1r1 | 26 -> 26 / 26 | 2/2 | 650.05 -> 650.05 | 98.80% | 95.74% | Yes |
| 2027_d1r2 | 25 -> 25 / 25 | 2/2 | 747.71 -> 747.71 | 74.97% | 78.51% | Yes |
| 2027_d2r1 | 29 -> 29 / 29 | 2/2 | 273.64 -> 351.97 | 98.39% | 73.52% | Yes |
| 2027_d2r2 | 20 -> 22 / 22 | 1/1 | 469.90 -> 475.45 | 82.79% | 50.69% | Yes |
| NewPassages | 45 -> 47 / 63 | 0/0 | 0.00 -> 0.00 | 3.22% | 41.29% | No |
| mapping_example_1 | 14 -> 14 / 14 | 2/2 | 507.52 -> 507.52 | 49.09% | 95.5% | Yes |
| mapping_example_1_cyan_tiles | 14 -> 14 / 14 | 2/2 | 508.38 -> 508.38 | 70.23% | 95.8% | Yes |
| mapping_example_2 | 16 -> 16 / 20 | 1/1 | 87.37 -> 87.37 | 6.60% | 62.29% | No |
| mapping_example_3 | 22 -> 22 / 22 | 2/2 | 232.56 -> 232.56 | 29.21% | 48.39% | Yes |
| world1 | 45 -> 45 / 63 | 1/1 | 65.28 -> 65.28 | 2.91% | 72.1% | No |
| world2 | 35 -> 35 / 51 | 1/3 | 212.17 -> 212.17 | 3.68% | 70.42% | No |
| world3 | 46 -> 47 / 76 | 2/4 | 187.39 -> 189.26 | 3.02% | 76.38% | No |
| world4 | 47 -> 49 / 96 | 2/4 | 64.82 -> 64.82 | 4.40% | 51.72% | No |

D2R2 opened a passage from a position 23 mm off centre and checked its side beams again after advancing. Two full-length runs scored 475.45. A slower concurrent run reached 22 tiles but exited early at 291.616 simulated seconds with 251.99 points. NewPassages released a wheel before pivoting twice in separate matches. It traded (7,4) for (0,4), (1,4) and (1,5), and earned no points. A concurrent run ended before the jam at just seven tiles.

World4 favours the wider side opening and used less charge while reaching two more tiles. World3 spent an extra 1.20 percentage points of charge to travel one more tile. The first runs of world4 and world1 scored 58.57 and 33.04. A slow standalone world4 repeat scored 20.00 before a subsequent standalone match recovered the baseline. Abrupt simulation slowdowns can make the time estimate trigger an early exit even when plenty of battery remains. Run one Webots instance at a time for validation.

[All recorded outcomes for this build](crossing_results.csv) include slow runs. The comparison script accepts repeated `--repeat <folder>` options, checks the uploaded controller on each run and flags every regression even if a later attempt recovers. The full log archive is crossing_runs.zip.

## Earlier Area 4 and battery tests

Controller 8015dd5 ran on the 13 bundled public worlds in Webots with the Erebus 27 supervisor. The hidden .Tests world is a diagnostic fixture. These are practice layouts. Baselines use earlier runs of the preceding controller and the same revised geometry audit. World4's custom mesh is included, changing the access estimate from 99 to 96. See [the comparison](energy_results.csv) for the actual tile differences, simulated seconds, checkpoints, rings and faces. Run `python compare_runs.py --baseline <old folders> --current <new folders>` to verify all 13 uploads and flag lower totals. The check returns a failure for the first D2R2 run below.

| World | Tiles before -> after / estimated | Checkpoints | Points before -> after | Battery left | Correct map | Home |
| --- | --- | --- | --- | --- | --- | --- |
| 2027_d1r1 | 26 -> 26 / 26 | 2/2 | 650.05 -> 650.05 | 98.80% | 95.74% | Yes |
| 2027_d1r2 | 25 -> 25 / 25 | 2/2 | 747.71 -> 747.71 | 74.97% | 78.51% | Yes |
| 2027_d2r1 | 29 -> 29 / 29 | 2/2 | 273.64 -> 273.64 | 98.41% | 73.12% | Yes |
| 2027_d2r2 | 22 -> 20 / 22 | 1/1 | 434.63 -> 469.90 | 69.58% | 49.12% | Yes |
| NewPassages | 44 -> 45 / 63 | 0/0 | 0.00 -> 0.00 | 3.70% | 39.96% | No |
| mapping_example_1 | 14 -> 14 / 14 | 2/2 | 507.52 -> 507.52 | 49.09% | 95.5% | Yes |
| mapping_example_1_cyan_tiles | 14 -> 14 / 14 | 2/2 | 508.38 -> 508.38 | 70.23% | 95.8% | Yes |
| mapping_example_2 | 16 -> 16 / 20 | 1/1 | 87.37 -> 87.37 | 6.60% | 62.29% | No |
| mapping_example_3 | 22 -> 22 / 22 | 2/2 | 232.56 -> 232.56 | 29.21% | 48.39% | Yes |
| world1 | 44 -> 45 / 63 | 1/1 | 64.98 -> 65.28 | 2.91% | 72.1% | No |
| world2 | 35 -> 35 / 51 | 1/3 | 158.64 -> 212.17 | 3.68% | 70.42% | No |
| world3 | 45 -> 46 / 76 | 2/4 | 183.66 -> 187.39 | 4.22% | 74.8% | No |
| world4 | 45 -> 47 / 96 | 2/4 | 48.82 -> 64.82 | 3.16% | 51.72% | No |

The table keeps the first run on each world. Both the old and new uploads repeated D2R2 at 22/22, 434.63 points and 51.75% map correctness with 83.44% charge left. The first new run missed (0,4) and (1,4) in world coordinates but scored a higher-value ring. All runs on D2R2 credited four rings and three faces and returned home. The narrow crossing remains sensitive to small changes in approach.

The first 13 matches totalled 4006.79 points against 3897.96 previously. All submitted a map and received Successful Exit. Seven returned home. NewPassages still needed a supervisor relocation after a stalled turn. No new relocations or recorded misidentifications occurred. World4 exchanged an edge visit at (5,4) for three new tiles. It still credited no signs. World3 has curves and partitions but no custom Area 4. Neither large world has a charging pad. World3 used less charge, while world4 spent more of its reserve exploring. Both remain incomplete.

The controller follows observed green, orange and red passage crossings and marks Area 4 with its border according to Regole.pdf pp. 27-28. If another passage contradicts this interpretation, it retains measured geometry for that connected section. Strongly asymmetric beams in Area 4 enable side routes and wider diagonal detours when progress stalls. The robot still selects tile-based goals. On long routes without a known supply it can accept a stable landing inside a known tile at low charge, limit costly stalled probes and spend more of the remaining charge far from home.

## Navigation

The initial heading defines north. GPS and wheel motion are combined every 32 ms. The controller explores the nearest frontier over known crossings. Close asymmetric beams trigger local path planning and a second attempt beside a partition when side clearance permits. A blocked crossing alone does not draw an entire wall. A clear head-on measurement can reopen a previously inferred wall. Verified crossings store a track for recovery. A supervisor relocation resets the GPS and encoder estimates and retains map observations.

The 2027 rules in ../Regole.pdf sections 5.6.9 and 5.7 allow an exit anywhere. An identified token and an exit on the start tile earn 10% extra. Exploration gets priority over a long return. Once out of frontiers, the controller returns if the route fits the remaining time and energy. Otherwise it sends the map, requests evaluation and exits in place. A low-time or low-energy guard can interrupt a manoeuvre. Successful Exit in the event history records the exit command even off start. Check the home flag and Exit Bonus separately. The working directory contains live_map.json and submitted_map.json. Logs distinguish a settled edge visit, a blocked route, a relocation and the final home position. A tight corner, an internal wall or an unrecognized terrain can still interrupt exploration. Wall segments are approximate, especially on tiles with internal partitions.

## Vision

rings.py uses the camera lens position and heading to combine readings of cropped rings on each wall. Both cameras stay active through turns. Short approaches bring confirmed targets within reporting range, with a stationary pause before sending coordinates. Single-colour disks, off-centre signs, clipped faces and distant targets can still go unreported. The controller rejects ring sums outside the supervisor's valid range.

faces.py uses the model embedded by build_controller.py from face_weights.npz. It aligns the face at five-degree intervals and requires agreement between the closest reference and the neural network, plus multiple consistent frames. The 256-input, 24-hidden-unit network has harmed, stable, unharmed and reject outputs. [vision] logs detections. [face] and [ring] log transmissions. Only the supervisor history confirms points. The turn label means at least one observation was taken during rotation.

### Printed faces and 3D decoys

Regole.pdf section 3.8 item 4 (page 20) excludes 3D faces from both reports and map submissions. There is no fake report code. Before face voting, faces.py rejects dense masks with unusually thick strokes. This is a visual heuristic using the native cameras, without depth sensing. The normal neural and reference checks still apply.

decoy_samples.npz contains D1R1 camera frames and simulation timestamps. The first three frames are printed H/S/U faces and the remaining five are 3D decoys. Run `python -m unittest test_rings` to check the filter and map exclusion. The additional filter preserved all 208 previously accepted face frames across 36,460 competition frames and all 39 accepted example frames. These are individual frames, not unique victims. The archived supervisor runs below predate this extra filter.

## Fast camera tests

Run `python replay.py recordings` to recheck the locally saved captures or `python replay.py recordings/v9_match_2027_d2r2` for one map. The recordings directory is excluded from Git. This reads compressed BGRA images, local positions, angles and camera sides without opening Webots. It uses the detector in the working directory. Running `python camera_review.py <capture-directory>` regenerates camera_review.html. The image shown is only the confirming frame. The robot may have seen the other bands in earlier frames.

Record a fresh set with the following commands. Use an unused directory and run one Webots instance at a time for more consistent speed.

```powershell
$env:V9_CAPTURE = "1"
python verify_matches.py --output .\capture
Remove-Item Env:V9_CAPTURE
python replay.py .\capture
python camera_review.py .\capture
```

In capture mode the isolated verifier keeps both cameras enabled and writes a single frames.bin per match at 64 ms intervals. It disables the supervisor window in the copied world. Normal matches still read active cameras every 32 ms and turn them off after a sustained stop. Replay may miss fast turns or produce different confirmations. It cannot evaluate points, braking distance, route changes, real-time limits or battery use. Rebuild and run verify_matches.py without V9_CAPTURE for those checks.

The model and rotation references can be regenerated from local Erebus textures with `python train_faces.py --save face_weights.npz`. Rebuild after replacing weights. The live detector accepts minor clipping of the face outline and searches for multiple signs on a single wall. Rings may have repeated colours. A face requires agreement across frames and between the neural net and the orientation reference.

## Fast route tests

Run `python fast_routes.py world3 world4 mapping_example_3` for a CPU-only check or add `--unlimited` to isolate navigation from battery constraints. The simulator runs the controller against approximate wheel motion, seven beams, floor colours and the installed battery rules using commanded wheel speeds. It omits camera images, supervisor scoring and Webots collision physics. Routes can diverge substantially at partitions. The battery-aware world3 test took 6.1 wall seconds and estimated 49 tiles. Webots took 95 seconds and measured 45. Recheck changes with `python verify_matches.py world3 world4 mapping_example_3`.

Camera replay took 18.5 seconds for 36,460 frames across the four competition recordings, compared with about 742 seconds for capture. This speeds up detector iteration only.

## Previous half-wall and sign tests

See [competition readiness](READINESS.md) and [v9 components](v9_components.csv). D1R1 through D2R2 are practice benchmarks from the local game/worlds directory. Section 5.3 of Regole.pdf states that the actual competition worlds are revealed just before play. The tests below used the local R2023b installation and isolated Erebus 27 supervisor, without a remote controller connection.

Controller 937129d projects camera samples into 5 mm bands at quarter-wall positions. It combines independent frames, requires three consistent samples per band and keeps conflicting evidence out of reports. The cameras can scan from offset lanes. Short approaches are limited by range, time, terrain and energy. Backtracking may collect a nearby ring once a station is known. The upload uses no world files.

| Practice world | Estimated tiles | Checks | Real faces | Valid rings | Map | Score |
| --- | --- | --- | --- | --- | --- | --- |
| 2027_d1r1 | 26/26 | 2/2 | 7/8 | 5/5 | 95.74% | 650.05 |
| 2027_d1r2 | 25/25 | 2/2 | 6/6 | 4/6 | 78.51% | 747.71 |
| 2027_d2r1 | 29/29 | 2/2 | 1/12 | 2/9 | 73.12% | 273.64 |
| 2027_d2r2 | 22/22 | 1/1 | 3/17 | 4/12 | 51.75% | 434.63 |

All four runs returned home with zero misidentifications and zero relocations. The score rose from 1909.24 to 2106.03 while the number of credited signs stayed at 32. The D2 runs traded three faces for three rings. Do not infer repeatability from a single run.

Run `python reachability.py <match-folder> [<match-folder> ...] --prior <previous-batch-directory>` to generate reachability.csv. Repeat --prior for other batches. It checks matching world files and compares the real supervisor tracks with each sign's facing direction and 60 mm radius. An asterisk in console output means confirmed by vision. "In range" and "prior pass" show physical proximity only. "Estimated" uses a start-connected 37 mm radius clearance model. "Tight" only passes at 35 mm. "Blocked estimate" fails both. These estimates are conservative near holes and omit wheel and turning dynamics. The CSV also records the 42 mm result. Ignore Fake and InvalidRing rows when counting missed valid signs.

### Other worlds on the same upload

| World | Estimated tiles | Checks | Map | Score | Home |
| --- | --- | --- | --- | --- | --- |
| mapping_example_1 | 14/14 | 2/2 | 95.50% | 507.52 | Yes |
| mapping_example_2 | 16/20 | 1/1 | 62.29% | 87.37 | No |
| mapping_example_3 | 22/22 | 2/2 | 48.39% | 232.56 | Yes |
| world3 | 45/76 | 2/4 | 71.65% | 183.66 | No |
| world4 | 45/99 | 2/4 | 18.38% | 48.82 | No |

The three field exits were at 6.60%, 2.89% and 6.68% battery respectively. The local span_review.zip stores all nine matches, the tested bundle and the offline reachability analysis. No supervisor relocation or misidentification occurred in these runs.

## Previous competition scoring and sign audit

Run the following from this folder, choosing a fresh output directory.

```powershell
python verify_matches.py --output .\route_tests\matches 2027_d1r1 2027_d1r2 2027_d2r1 2027_d2r2
Get-ChildItem .\route_tests\matches -Directory | ForEach-Object { python audit_signs.py $_.FullName }
```

The audit reads the world only after the run. It uses the official colour sum and compares the controller's confirmed signs, submitted matrix and radio packets with sign positions. Check any REVIEW lines against the supervisor history. Counts below are supervisor type bonuses divided by the full valid world inventory, including signs that might be inaccessible. Each unique report in the final runs earned its type bonus. No decoy or invalid ring appeared in the confirmed signs, map or reports across either batch. The local competition_review.zip contains the two controller versions, logs, maps and a sign-by-sign CSV.

| World | Tiles | Checks | Faces | Rings | Fake faces | Invalid rings | Map | Before | Final |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 2027_d1r1 | 26/26 | 2/2 | 7/8 | 5/5 | 5 | 0 | 95.74% | 543.54 | 650.05 |
| 2027_d1r2 | 25/25 | 2/2 | 6/6 | 4/6 | 4 | 3 | 78.51% | 652.60 | 747.71 |
| 2027_d2r1 | 29/29 | 2/2 | 3/12 | 1/9 | 7 | 3 | 72.37% | 186.03 | 220.95 |
| 2027_d2r2 | 22/22 | 1/1 | 4/17 | 2/12 | 16 | 1 | 52.11% | 208.30 | 290.53 |

The same upload (4851152) returned home on every competition map with zero relocations and misidentifications. Total score rose from 1590.47 to 1909.24. Map correctness decreased on D1R2 and D2R1. One complete run per version cannot establish reliability across physics seeds or loads. The robot confirmed 43 real signs and reported 32. D2R1 had eight confirmations without reports and D2R2 had three. D2R2 had another 20 real signs without confirmation.

The camera checks a solid yellow disk across centre and outer-rim views. Both faces of a shared wall can appear in the same submission cell. Angled range readings add wall evidence to the scoring map independently of navigation. Extra sign approaches use previously crossed routes and avoid departures from contact pads. Earlier trials that stopped mid-survey lost access to two D2R2 tiles or four D2R1 tiles and were discarded.

## Earlier supervisor validation

validation_runs.zip contains logs, map snapshots, the offline audit and the upload SHA256. One run per world used the same bundle with output redirected. No misidentifications or relocations were recorded. The competition maps improved from 12 to 26 correct type bonuses. Counts below are awarded bonuses. They do not measure every sign visible in the recordings.

| World | Estimated tiles entered | Accessible checkpoints | Rings | Faces | Map | Score | Home |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 2027_d1r1 | 26/26 | 2/2 | 4 | 6 | 95.70% | 543.54 | Yes |
| 2027_d1r2 | 25/25 | 2/2 | 3 | 6 | 81.46% | 652.60 | Yes |
| 2027_d2r1 | 29/29 | 2/2 | 1 | 2 | 75.45% | 186.03 | Yes |
| 2027_d2r2 | 22/22 | 1/1 | 2 | 2 | 42.91% | 208.30 | Yes |
| mapping_example_1 | 14/14 | 2/2 | 5 | 3 | 93.58% | 502.07 | Yes |
| mapping_example_3 | 22/22 | 2/2 | 1 | 2 | 44.90% | 226.40 | Yes |
| world3 | 45/76 | 2/4 | 1 | 1 | 61.52% | 132.54 | No |
| world4 | 45/99 | 2/4 | 0 | 0 | 14.44% | 46.93 | No |

The robot entered all six estimated reachable tiles containing curves across the last three worlds. Entry does not establish that it traced or mapped each arc correctly. World3 and world4 have no contact tiles and ended with 6.88% and 6.68% battery respectively. World3 marks (0,5) as both checkpoint and floorless trap, excluded from accessible checkpoints. The mapping_example_1 north face at local (1,1) was confirmed during rotation and reported as U.

## Previous turn scanning and exit tests

The vision_runs.zip archive contains the per-run logs, submitted matrices, live maps and audit summary. Both day-one maps, day two round two and the example ran before the last 5 mm corner adjustment. Day two round one was retested after that adjustment. All used the same camera and exit logic. No supervisor relocations or misidentification penalties occurred. Ring and face counts are supervisor type bonuses.

| World | Accessible tiles entered | Checkpoints | Correct rings | Correct faces | Map | Exit |
| --- | --- | --- | --- | --- | --- | --- |
| 2027_d1r1 | 26/26 | 2/2 | 1 | 4 | 92.55% | Home, +11 |
| 2027_d1r2 | 25/25 | 2/2 | 3 | 2 | 82.04% | Home, +22 |
| 2027_d2r1 | 29/29 | 2/2 | 1 | 1 | 72.40% | Away, map bonus +60.81 |
| 2027_d2r2 | 22/22 | 1/1 | 0 | 0 | 39.85% | Home, no bonus |
| mapping_example_1 | 14/14 | 2/2 | 5 | 2 | 92.66% | Home, +20 |

Coverage estimates include edge visits. Individual runs do not establish reliability on new maps, under other machine loads or across physics seeds.

## Earlier navigation baseline (before turn scanning and face reporting)

The same bundle completed the five runs below. Every run submitted its map, received Successful Exit, and had zero supervisor relocations and zero recorded misidentifications. The archive supervisor_runs.zip includes the track and event logs, controller output and map JSON for each run.

| World | Accessible tiles entered | Checkpoints | Exit time (sim s) | Map correctness | Correct circle types |
| --- | --- | --- | --- | --- | --- |
| 2027_d1r1 | 26/26 | 2/2 | 146.688 | 90.43% | 0 |
| 2027_d1r2 | 25/25 | 2/2 | 202.752 | 81.07% | 3 |
| 2027_d2r1 | 29/29 | 2/2 | 450.048 | 70.64% | 1 |
| 2027_d2r2 | 22/22 | 1/1 | 349.216 | 39.85% | 0 |
| mapping_example_1 | 14/14 | 2/2 | 83.104 | 90.83% | 4 |

One pass per map does not establish reliability across physics seeds or machine loads. Earlier runs had incomplete coverage, relocations and a real-time timeout. The controller now estimates how many simulation seconds fit within the remaining real time. Under load it may return before completing exploration. Day two round one had about 30 simulated seconds in reserve. Day two round two still has significant map errors.
