# Reading correction for the interim stage-02 snapshot

This snapshot was taken while eight resumed workers were still active. Its
`invalid_incomplete: 9` combines **one confirmed process failure** with **eight
workers whose completion records had not yet arrived**. It must not be reported
as nine failed trials. The 44 completed summaries comprised 33 settled and
11 upright-but-unsettled cases; those reductions are unchanged.

The confirmed failure was `shell_A_rp000_pm008_wp000`, with recorded process
exit 139. Its directory contained `registered_before_setup.json` and workspace
files, but no `initialized_before_control.json`, rollout or summary. Thus the
requested release state and a controlled episode were not confirmed for that
attempt. This is a setup/process failure, not a physical fall.

The isolated diagnostic repeat is a separate attempt; it must not replace the
original failed point or be silently included in the original campaign grid.

The original source, report, plots and artifact manifest are preserved. This
later reading note is outside that original manifest. The revised analyzer
uses **pending/unresolved** for an existing setup directory with neither a
completed summary nor an exit/error record. Final campaign analysis should run
after all worker completion records have been reconciled.
