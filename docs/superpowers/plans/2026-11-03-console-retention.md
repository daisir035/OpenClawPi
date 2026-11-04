# Bounded local and edge GUI archives

User requested limits on both machines and removal of old logs/images. Use one standard-library collector for UUID task directories under the local console and edge gui roots. Default: local 32 MiB, edge 16 MiB, 20 tasks, 3 days. Delete oldest eligible tasks when any threshold is exceeded. Reserve 8 MiB before a new task; refuse dispatch if protected data prevents reservation. Per-task logs also have a 256 KiB text budget.

Protect active tasks and latest_grab.json's referenced directory. Local unfinished records remain protected because an SSH-disconnected task may still exist remotely. Until fresh remote protection metadata arrives, keep local saved grasp plans. The remote supervisor runs inside the existing hardware flock, passes stdin/stdout unchanged, preserves the lock descriptor in its child, performs GC only before/after the whole task, and keeps the current task for artifact transfer. Do not clean calibration, code, models, imported plans or other non-UUID experiment folders.

- [x] Test oldest-first/count/bytes/age cleanup, failed records, active/reference protection, invalid reference, symlinks, protected overflow and dry-run.
- [x] Test edge supervisor's interactive stdin, exit code and refusal before launching a child when space cannot be reserved.
- [x] Integrate local start/end maintenance and remote wrapper supervisor; expose bounded storage status in GUI.
- [ ] Independent review, deploy, dry-run then apply existing archive cleanup, validate live camera/GUI within limits and preserve referenced plan.
