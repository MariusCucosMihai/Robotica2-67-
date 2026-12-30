# Erebus v9 competition checklist

Basis is [Regole.pdf](../Regole.pdf), dated 8 September 2026. This is a practice assessment. The event organizer decides eligibility and local variations. Section 2.3 requires checking updates. The international 2027 PDF published at https://junior.robocup.org/wp-content/uploads/2026/11/RCJRescueSimulation2027-final.pdf has a later revision date. Confirm the applicable edition with the event.

## Before registration and submission

- [ ] Check the event format, eligibility, timetable, rubrics, referee web form and submission channels. Local formats can vary (pp. 8-9, 23-24, 29).
- [ ] Establish authorship and permissions. External work needs credit and licensing review. Section 1.4.4 discourages complete outside solutions and section 4.6 checks student ownership. This project has received substantial AI coding assistance. Ask the organizer how to handle that assistance, disclose it accurately and have students independently implement and understand what they submit. Do not present generated code as entirely student-written. Credit libraries and review permissions for training textures, test frames and model references before public distribution.
- [ ] Each student needs a technical role and must be able to explain their own contribution. Rehearse modifying the controller without outside help. Observe mentor restrictions in sections 2.4-2.5. No external contact during the Technical Challenge (p. 31).
- [ ] Prepare source, inspection form, TDP in the supplied template, poster file and physical poster, project video and separate server-client demonstration video on the provided example map (pp. 23 and 32). The PDF sets a documentation deadline three weeks before day one. Confirm actual dates and any earlier code deadlines.
- [ ] Check the general BOM requirement (p. 11) with the simulation organizer. Transfer [v9_components.csv](v9_components.csv) into their template as needed. Fill in status and any real costs. Simulator points are distinct from prices.

International weighting in section 6.1 assigns 60% to normalized field scores after omissions, 20% to documentation and 20% to the Technical Challenge. Within documentation the paper is weighted 60%, project video 20% and poster 20%. The raw practice sum is only a comparison metric.

## Robot and match rehearsal

- [x] [v9.json](../v9.json) matches the local customizer cost and component limits (p. 21). Two wheels cost 600 points, seven distance sensors 350, two 64 x 64 cameras 1400, colour sensor 100, GPS 250, IMU 100, gyro 100 and accelerometer 100. Total 3000 of 3000.
- [x] The controller uses onboard readings and supervisor messages. Offline scripts read world files for testing only. Never include world data, token inventories or reference paths in the controller. Competition layouts are revealed just before play (pp. 22 and 24).
- [ ] Test the actual remote controller on the team computer and organizer server with Ethernet and the specified Webots version. Rehearse starting within two minutes, hands off after start, and code freeze by the announced deadline. Verify NumPy, OpenCV, GPS, wheel direction, reports, map upload and exit on a fresh setup. Local tests used R2023b. The [Erebus 27 release](https://github.com/robocup-junior/erebus/releases/tag/v27.0.0) targets R2025a. Local supervisor tests bypass the uploader and do not test this network path.
- [ ] Confirm graphics against pp. 14-15. Ambient occlusion and texture quality low, texture filtering 4, shadows and anti-aliasing off unless superseded. Test fresh worlds and repeated runs with sensor noise and different loads. Both deadlines apply, eight simulated and ten real minutes.
- [ ] Exercise forced relocation, range and stopping checks. Confirm the one-second stop within 60 mm, five-second recharge, hole recovery and the L packet after relocation. The return-home bonus requires a token identification and exit at start. Ending elsewhere is allowed (pp. 22-26 and 29).

## Remaining engineering risks

- [ ] Finish exploration on maps without cyan pads. Stalled probes are now limited and known crossings can finish off-centre on low battery. Large courses still exceed the available charge. Verify several unknown layouts with holes, swamps and long corridors.
- [ ] Increase real-face coverage and the number of confirmed offset signs reached safely. Exclude 3D fakes and invalid ring sums from both reports and map.
- [ ] Improve the optional map bonus. Handle curved vertices, classify obstacles as x, order shared-wall symbols deterministically by map position and represent Area 4 and its border with asterisks (pp. 27-28). The robot now masks observed Area 4 tiles and borders, except where conflicting passages leave the area uncertain. The local planner can widen diagonal detours after a stall. Long diagonal corridors crossing several tiles still need testing (pp. 15-16).
- [ ] Review the evidence after each run. A position on the front side within 60 mm establishes physical proximity only. It cannot establish visibility, a stable reporting stop or reliable access in another run.
