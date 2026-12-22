# Generic IOC ioc-supplies

The power-supply family's image, for GEECS (geecs-epics decision 14: setpoint
devices are plain records; decision 11: one image per family). It is built
on epics-containers' `ioc-streamdevice` developer image (2.8.26ec6), so it
carries everything that image does: asyn, StreamDevice, calc, sequencer,
sscan, busy, autosave, std, iocStats and pvlogging. On top of that it adds:

| Module | Version | Source | Reuse (decision 10) |
|---|---|---|---|
| emqComposite | local | ours (`emqComposite/`): the EMQ triplet's polarity sequence, an SNL program | written: nothing to reuse |

## Why ours

geecs-epics' plain supplies (eztest1, fpstest1, tdktest1, emqtest1-ps) run
on the upstream `ioc-streamdevice` runtime, with their protocols mounted from
the instance. The EMQ triplet's composite cannot. The maintainer ruled
(2026-10-30, geecs-epics #82) that its zero-current polarity sequence is EPICS
records plus an SNL state machine.

The upstream runtime carries `libseq` and `snc` but no compiler. An SNL
program has to be translated, compiled and linked into the IOC, with its
registrar in the dbd, so it cannot be added to a published runtime. The
program therefore lives here.

The image is named by family (decision 11: "by family when more drivers will
join it"). It carries the same modules at the same versions as the upstream
image, so the family's StreamDevice supplies can move onto it when that
helps.

## Build

No vendor code is inside, so the image is published. CI builds on every
push. On a git tag (CalVer `YYYY.M.N`, never re-pushed) it pushes
`ghcr.io/geecs-bella/ioc-supplies-runtime:<tag>` and
`ghcr.io/geecs-bella/ioc-supplies-developer:<tag>`. A pre-release tag
(`2026.10.1b6`) publishes a branch for bench work, as a GitHub
pre-release (the workflow marks every `b` tag so).

CI runs the template's test, and then `tests/run-emq-test.sh`. That test
starts the IOC with the composite's records, local stand-ins for the unit
and the relay, and one `emqComposite` instance. It checks that a flip ends
"polarity neg", that an out-of-range put is refused, and that a flip with the
current's readback frozen (`DISA`: no alarm, an old time stamp) aborts at the
coil with the coil unmoved. It checks that a put met with an INVALID output
or current readback is refused, the state idle and the unit untouched, and
that an output-on request met so is refused too. It also fails if any abort reason in the source is
longer than 22 characters, so every message carries its reason whole.

The repository is public. The ghcr package was created while the repository
was private, and it keeps its own visibility until that is changed in the
organisation's package settings. Until then a host cannot pull anonymously,
and bench proofs load a build of the tagged commit with `docker load`.

For development only, a local build:

    docker build --platform linux/amd64 --target runtime -t ioc-supplies:local .

ibek-support is pinned to `8545fa2`, the commit the base image was built
with.

The image creates the user `emq_composite` (uid/gid 1990). The EMQ
composite's container runs as it, so that its CA links write under a name
no other container has. The image's default user stays root.

`ibek runtime generate2` removes and recreates `/epics/runtime`, so that user
owns `/epics` itself (not recursively) and `/epics/runtime`. Inside its own
container it could therefore rename entries of `/epics`. The container holds
nothing else of value, and the composite's config is mounted read-only.

## emqComposite

The program `emqComposite` runs once per magnet, after iocInit:

    seq emqComposite, "P=undulator:emqtest1:,CH=ch1,SUP=undulator:emqtest1_ps:,PLC=undulator:plctest1:,COIL=15,STATE=/epics/emq-state"

`STATE`, optional, is a directory on a volume that outlives the container
(the image creates `/epics/emq-state`, owned by `emq_composite`, so a new
named volume mounted there takes that owner). See "At start".

It sequences the composite's records, which belong to the instance
(geecs-epics `services/undulator/supplies/emqtest1/config/`): the signed
setpoint, the output request, `busy`, `state`, `message`, `reset` and the
named values.

**Trusted readbacks.** The unit's current, its output and the relay's coil
count only while they are connected and below MAJOR severity.
- **Before anything is written**, a put that meets an untrusted one is
  refused (below); **after the first write**, a decision or a wait that
  meets one aborts.
- **Before the coil write**, the current and the output are read again
  (`pvGet`, 2 s). Each must be stamped within 2.5 s, trusted, under the
  threshold and off. A readback that stopped updating without an alarm
  cannot pass.

**A setpoint put** is refused by the program if `|value|` exceeds `imax`
(the record has no output link, so its alarm alone stops nothing).
- **Same polarity, or 0 A:** the program sets the unit's current directly,
  but only while the unit's output is on. An output that is off stays off
  until the operator turns it on with `output_CH:SP`, the explicit intent.
- **The other sign:** the program runs the polarity sequence.
  1. Set the unit to 0 A.
  2. Wait for |I| below the threshold, held for the hold time.
  3. Turn the output off, and wait for it to read off. This step is skipped
     if the output was off already.
  4. With the output off, wait for |I| below the threshold, held again.
  5. Write the coil (`{PLC}do_ch{COIL}:SP`), and wait for its readback.
  6. Wait the contact settle time. The coil bit is the PLC's register, not
     the contact.
  7. Turn the output back on, and wait for it to read on. This happens
     **only if it was on before the sequence**, and only if the unit shows no
     fault, front-panel off or interlock.
  8. Set |value|, and wait until the unit's programmed current reads it.

**An off by anyone else.** If the output goes off during a sequence without
the program (front panel, interlock), the sequence aborts. An output someone
else turned off is never turned back on.

**Refusals before anything is written.** A put whose relay, output or
current readback the program cannot trust at that moment (disconnected, or
MAJOR or worse) is refused: "refused: <which> readback lost", `busy` back to
0, nothing written, the output untouched. A put made just as a unit IOC
restarts can meet that: the client's access rule may already see the
readback while this program's own channel is still coming back. Until
2026.12.1b1 these were aborts, which turn the output off under whatever
current flows, for a request that was never started. Since 2026.12.1b2 an
output ON request is refused the same way; an output OFF request is sent all the
same (what the operator asked for) and not waited on: "off sent, readback
lost".

**Aborts.** Any failed write, timeout, mismatch, or untrusted readback
mid-sequence aborts. **An abort writes nothing**: the unit (its current and
output) and the relay are left as they are, for the operator to put right
(the maintainer, 2026-12-08: "just leave things as is and let the operator
fix what needs to be fixed"). The channel latches:
- `state` goes to `aborted` (MAJOR), and `busy` to 1;
- `message` is "ABORT <reason>"; reasons are at most 22 characters.

A sequence aborted part-way stops where it was. By step: in steps 1-2
(zeroing) the unit is at 0 A programmed, its output as it was; in steps 3-6
(output off, the coil, the settle) the output is off; in steps 7-8 (output
on, |value|) the output is on, at 0 A or |value|. The relay is wherever it
was. While aborted every put but the reset is refused, so the operator's way
to the output is the reset and then `output_CH:SP`; if the reset is refused
too (the coil's readback lost, u-plc down), the unit's front panel. Until 2026.12.1b2 an abort
put the output off, under whatever current flowed (the inductive kick of the
maintainer's flyback question), and retried every 2 s until it read off.

**Reset.** A reset is taken only in `aborted`, only if it was made after the
abort (its event flag is cleared on abort entry), and only while the
output's readback is trusted at that moment (its state known, whatever it
is; otherwise "<reason>; reset: output?"). It is also taken only while the relay's coil readback is trusted
at that moment: connected, read again (`pvGet`, 2 s), and below MAJOR.
Otherwise the message says "<reason>; reset: relay?" and the channel stays
latched. Without this, a reset after a start with plctest1 down would take a
guessed coil (0), and the real coil, once read, would look like a moved relay
and abort under load. The coil's readback posts on change only, so its time
stamp is no age, and the read itself is the check. A reset that arrives in any other state is consumed and does
nothing. The instance's access security refuses it anyway unless the state
is `aborted`.

**Relay watch.** A coil readback that changes aborts (nothing written): the
relay moved, whether by a PLC reboot, NI's shared-variable engine or a
spoofing client. The latch refuses every put until the operator has looked
and reset.

A coil readback that is merely untrusted while idle (one failed PLC poll, or
a plctest1 restart) does **not** touch the output. The magnet goes to
`relay_unknown` (MAJOR, puts refused). It returns to idle when the readback
is trusted and unchanged, and aborts if the readback comes back changed.
Mid-sequence, an untrusted coil aborts.

**Puts during a sequence.** `busy` goes to 1 as the put is taken. The
instance's access security refuses setpoint and output puts while `busy` is
1. A put that slips into the instant before is dropped when the sequence
ends, not queued.

**At start** nothing is written. With `STATE`, each channel keeps one file,
`STATE/emq_<CH>.state`, written whole (a temporary file, fsync, rename,
directory fsync), so a kill leaves the old file or the new one:

| The file says | Written | At start |
|---|---|---|
| `dirty sequence` | before the first write of a polarity sequence; if it cannot be written, the put is refused ("refused: state file") and nothing is written | latched, "restarted mid-sequence: reset" |
| `dirty latched` | at every abort and every latch at start | latched, "restarted while latched: reset" |
| `clean coil=N` | at a sequence's end and at a reset (N the coil it left) | `relay_unknown` ("restarted: reading the relay", puts refused) until the coil's readback is trusted (read again, 2 s); then idle ("restarted: idle, as left") if it reads N, else latched ("restarted, relay moved: reset") |
| no file | (a first start, a new volume) | latched, "restarted, no saved state: reset" |
| anything else | | latched, "restarted, state unreadable: reset" |

A file is only rewritten before the change it covers, so it is never older
than the state it vouches for; never restore or copy one from elsewhere (to
force a latch, delete it). A same-sign set and an output request are single
writes that leave nothing half done, and do not dirty the file. Without
`STATE` every channel latches at start ("restarted: reset to resume"). A
reset is accepted once the output's readback is trusted. A restart
mid-sequence resumes nothing, and latches:
- after step 3, the output stays off;
- during steps 1-2, the unit is left at 0 A with its output on;
- the relay has not moved unless step 5 completed.

**Timeouts** are measured with the clock, not `delay()`, because `delay()`
restarts on a self-transition. The waiting states poll every 0.1 s.

**Three instances, one chain.** The instance runs one program per magnet, and
nothing serialises them. Three can sequence at once on the units' shared
9600-baud chain. Each write waits at most the protocols' lock timeout (5 s)
for the line, and the composite's output timeout (15 s) is above it.

**Links.** Every PV is a CA channel. `option -c` starts the program without
waiting for them to connect. The writes go out under the IOC's process user,
`emq_composite`, from the loopback, which is what emqtest1-ps
(`EMQ_PS_WRITER`, ASG `SUPPLY_LOCAL`) and plctest1 (`PLC1_EMQ_COMPOSITE`,
ASG `EMQ_COMPOSITE`, both with a loopback HAG under `asCheckClientIP`)
grant.

## Licence

GEECS's own work here is under `LICENSE`, the GEECS licence: BSD-style,
Copyright The Regents of the University of California, through Lawrence
Berkeley National Laboratory, as in GEECS-Plugins. That covers the
Dockerfile changes, `emqComposite`, the ibek support file under
`ibek-support-geecs/` and the docs. The files generated from epics-containers'
ioc-template keep their Apache-2.0 licence (`LICENSE-ioc-template`). The EPICS
modules come with the base image (not vendored) and carry their own
licences.

## Template Info

This repository was generated by
[ioc-template](https://github.com/epics-containers/ioc-template) 4.8.0. The
first commit is the generator's files, untouched. Its `.gitmodules` and the
ibek-support submodule, which copier's task would add, arrive with the next
commit, pinned
(`copier update -a --trust .` to update). The devcontainer and `./build`
work as in every epics-containers generic IOC.
