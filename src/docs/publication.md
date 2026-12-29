# Publication checklist

The intended destination is the existing `SW` branch of
`marwanhesham74/Chess_robotic_arm`. Integrate from its current tip to retain
remote history. Review the resulting tree and preserve credits and notices.

- Clear redistribution rights for the RF-DETR checkpoint, CAD meshes,
  third-party artwork and assets. Package metadata and asset provenance
  identify the review targets. They do not establish a root repository license.
- Review historical and current engineering artifacts for machine-specific paths,
  controller identities and data that should stay local. A basic token and
  private-key marker scan of the local baseline found no match. Complete the
  review on the exact tree and history that would be sent.
- The checkpoint is 127,926,335 bytes. For an approved release use the
  configured Git LFS filter and confirm the destination's LFS storage and
  transfer budget. Validate the staged pointer against the local digest.
  [GitHub Git LFS limits](https://docs.github.com/en/repositories/working-with-files/managing-large-files/about-git-large-file-storage)
- Stage only reviewed deliverables. Check `git diff --cached --check` and
  `git lfs status` before committing. Generated artifacts already tracked in
  history are unaffected by ignore rules.

With a reviewed local commit based on the current remote `SW` tip and approved
asset redistribution, verify and push from that checkout.

```bash
git lfs install --local
git fetch https://github.com/marwanhesham74/Chess_robotic_arm.git SW
git merge-base --is-ancestor FETCH_HEAD HEAD
git push --dry-run https://github.com/marwanhesham74/Chess_robotic_arm.git HEAD:refs/heads/SW
git push https://github.com/marwanhesham74/Chess_robotic_arm.git HEAD:refs/heads/SW
```
