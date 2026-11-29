# I-103 fixed goal-release comparison

[Recorded-pose goal movie](completed_stage01/eight_N_H_J_goal_1x.mp4): physical120–133s, 1×,261frames at20fps. N/H reuse the sealed I-99 recordings; J is the new I-103 episode. Actual goal hold begins123s. All three terminal133s new commands are UNHELD.

The first registered selection precedes J outcome reads. Display source was implemented/registered during J recording, before its own J array reads; reused N/H outcomes were already known. Source stage01 is preserved; stage02 adds explicit goal distance to the HUD without changing any cut or pose. No prephysics/blind implementation claim is made.

The raw normal is the original inferred estimator output before the extra control filter. Raw-current-native, control-base and actually used targets are distinct. Pressure is the last solved simulator sample, used only for evaluation. The new command follows the shown state; preceding inputs are displayed. J releases only the goal/rest control-normal filter; the movie shows its poor goal recovery honestly.

All261frames decode; all geometry and exact source-clock checks pass. Synthetic early-stop contracts require black panels after the actual stop, never a frozen or fabricated pose. Complete recordings made that fallback unnecessary here. MuJoCo displays recorded Gazebo/DART poses with integration functions forbidden. [Visual and numeric QA](visual_review.json) and [render manifest](completed_stage01/artifact_manifest.json) bind the encoded output.
