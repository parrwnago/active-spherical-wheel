# I-90 independent verification source stages

Before any numeric target/prediction arrays were opened, root source review
found the initial verifier used `actual_RMS >= floor` where the approved primary
rule requires the dynamic increment to exceed its floor. Preserve the complete
stage01 registration/source and its seven passing contracts. Stage02 changes
that comparison to strict `>` and adds one exact-boundary arithmetic contract.
The prospective policy and all physical predictions are unchanged. The resulting
eight contracts are eight unique checks, not fifteen across the two stages.
