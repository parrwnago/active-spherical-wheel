# I-104 full-route and goal comparison

- [Native N vs K, full0–133s at2×](full_stage01/eight_N_K_full_2x.mp4),1331frames.
- [H/J/K fixed120–133s goal window at1×](completed_stage01/eight_H_J_K_goal_1x.mp4),261frames.

N/H/J reuse sealed earlier episodes; only K is new. K is H plus the separately logged goal-only heading torque and retains H's control-normal filter. J's rejected release is absent from K. Full0–133 selection was prospectively added before the corrected valid K launch; the earlier H/J/K goal selection and all partial-stop rules remain preserved. Renderer implementation registration timestamps are separate from prospective selection. Final source v3 corrects only full100ms/goal50ms source-grid metadata wording; prior sources/registrations remain.

Every1592encodedframe decodes. All geometry checks pass for4robot bodies/111geoms; exact source pose clocks and per-panel held flags are checked. All complete133s terminal new commands are UNHELD. Synthetic partial-stop contracts require black NO RECORDED STATE panels after the actual stop, never frozen/fabricated recovery. The recorded Gazebo/DART poses are shown in MuJoCo with integration functions forbidden.

The HUD separates inferred raw normal, control normal, control-base and actually used targets, last solved simulator pressure, preceding applied commands and the new heading helper. Saved-H target error appears in the goal scene; saved-N target error appears in the full scene. These target comparisons are diagnostic, not causal shares. The helper ramp and torque act after the displayed state. The original native free-heading condition is truthfully false while the helper acts; declared policy validity is separate from unchanged12 physical performance checks. K remains experimental and does not settle under the required goal criteria. H passes its ten complete/moving full-route criteria but fails the two goal criteria; earlier paired0–45 prefix failures are separate.

The initial K stage01 attempt failed before workspace/plant creation with zero commands and no physical arrays. The corrected stage02 produced the sole K physical episode. This setup history does not add a scientific trial. [Visual/clock QA](visual_review.json) binds the final clips; the original registration/source stages and failed setup remain archived. No defaults or adoption decision are changed by rendering.
