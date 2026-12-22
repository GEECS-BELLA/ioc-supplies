/* emqComposite: the polarity sequence of one bipolar EMQ magnet (U_EMQTripletBipolar).
 *
 * One instance per magnet, after iocInit:
 *   seq emqComposite, "P=undulator:emqtest1:,CH=ch1,SUP=undulator:emqtest1_ps:,PLC=undulator:plctest1:,COIL=15"
 * The composite's records (geecs-epics services/undulator/supplies/emqtest1/config/
 * emq_composite.template) hold the signed setpoint, the output request, busy, state, message,
 * reset and the named values. This program only sequences. Access security refuses the
 * operator's setpoint and output puts while busy_CH is 1, and reset_CH unless state_CH is
 * "aborted".
 *
 * Readbacks. i_meas (the unit's measured current), out_rbv (its output) and coil_rbv (the relay
 * coil) are trusted only while connected and below MAJOR severity. Before anything is written,
 * a put that meets an untrusted one is refused; after the first write, any decision or wait that
 * meets one aborts. Immediately before the coil write, the current
 * and the output are read again (pvGet, 2 s) and must be trusted and stamped within the last
 * 2.5 s (the unit polls them every 1 s): a readback that stopped updating without an alarm
 * cannot pass.
 *
 * A setpoint put (|value| <= imax, else refused here: the record has no OUT link):
 *   - with the relay's present polarity, or 0 A: the unit's current is set directly, only while
 *     its output is on, and the programmed current is read back;
 *   - with the other sign: the polarity sequence
 *       0 A -> |I| < threshold held (zero timeout)
 *           -> output off, read back (output timeout); skipped if it was off already
 *           -> |I| < threshold held again with the output off (zero timeout)
 *           -> a fresh read of current and output -> coil write, coil readback (coil timeout)
 *           -> contact settle time
 *           -> output on, read back: only if it was on before the sequence, and only if the
 *              unit shows no fault, front-panel off or interlock
 *           -> |value|, read back as the unit's programmed current.
 *     If the output goes off during the sequence without the program (front panel, interlock),
 *     the sequence aborts: it never turns back on an output someone else turned off.
 * An output put (output_CH:SP, the operator's explicit intent) switches the unit's output and
 * reads it back. Nothing else turns an output on.
 *
 * Abort: any failed write, timeout, mismatch or untrusted readback mid-sequence. Nothing is
 * written: the unit and the relay are left as they are, for the operator. state "aborted"
 * (MAJOR), busy 1, message "ABORT <reason>", latched until a reset put made AFTER the abort and
 * only once the output's readback is trusted (its state known, whatever it is).
 *
 * Relay watch while idle: a coil readback that CHANGES aborts (nothing written): the relay moved. A
 * coil readback that is merely untrusted (a failed PLC poll, a plctest1 restart) does not touch
 * the output: the magnet goes to "relay_unknown" (MAJOR, puts refused) and back to idle when
 * the readback is trusted again and unchanged; changed, it aborts.
 *
 * Restart. Nothing is written at start. With STATE (a directory on a volume that outlives the
 * container) each channel keeps one file there, STATE/emq_CH.state, written whole and fsync'd:
 *   "dirty sequence"  before the first write of a polarity sequence (if it cannot be written, the
 *                     put is refused and nothing is written);
 *   "dirty latched"   on every abort and every latch at start;
 *   "clean coil=N"    at a sequence's end and at a reset, N the coil it left (last_coil).
 * At start a channel goes idle only on a clean file, and only once the coil's readback is trusted
 * and reads N (until then relay_unknown, puts refused). Anything else latches ("aborted",
 * "restarted ...: reset"): a dirty file (a kill mid-sequence: at 0 A with the output on during
 * steps 1-2, the output off after step 2 or the coil write; or a channel that was latched), no
 * file (a first start, a new volume), an unreadable one, or a relay that moved while the IOC was
 * down. A file is only ever rewritten before the change it covers, so it is never older than the
 * state it vouches for. A same-sign set and an output request are single writes that leave
 * nothing half done: they do not dirty the file. Without STATE every channel latches at start, as
 * before. A reset is accepted once the output's readback is trusted. Timeouts use the clock:
 * delay() restarts on a self-transition.
 */
program emqComposite("P=,CH=,SUP=,PLC=,COIL=,STATE=")

option +r;      /* reentrant: one instance per magnet */
option -c;      /* start without waiting for every channel to connect */

%%#include <math.h>
%%#include <stdio.h>
%%#include <string.h>
%%#include <epicsTime.h>
%%#include <errno.h>
%%#include <fcntl.h>
%%#include <unistd.h>

/* The composite's own records */
double sp;            assign sp           to "{P}current_limit_{CH}:SP";   monitor sp;
evflag sp_ev;         sync sp sp_ev;
short  out_req;       assign out_req      to "{P}output_{CH}:SP";          monitor out_req;
evflag out_ev;        sync out_req out_ev;
short  busy;          assign busy         to "{P}busy_{CH}";
short  step;          assign step         to "{P}state_{CH}";
string msg;           assign msg          to "{P}message_{CH}";
short  reset;         assign reset        to "{P}reset_{CH}";              monitor reset;
evflag reset_ev;      sync reset reset_ev;
short  neg_coil;      assign neg_coil     to "{P}config:negative_when_coil_{CH}"; monitor neg_coil;
double imax;          assign imax         to "{P}config:imax_a";            monitor imax;
double threshold;     assign threshold    to "{P}config:zero_threshold_a";  monitor threshold;
double hold;          assign hold         to "{P}config:zero_hold_s";       monitor hold;
double zero_timeout;  assign zero_timeout to "{P}config:zero_timeout_s";    monitor zero_timeout;
double out_timeout;   assign out_timeout  to "{P}config:output_timeout_s";  monitor out_timeout;
double coil_timeout;  assign coil_timeout to "{P}config:coil_timeout_s";    monitor coil_timeout;
double settle;        assign settle       to "{P}config:contact_settle_s";  monitor settle;

/* The unit (emqtest1-ps) and the relay (plctest1) */
double sp_raw;        assign sp_raw       to "{SUP}current_limit_{CH}:SP";
double sp_rbv;        assign sp_rbv       to "{SUP}current_limit_{CH}";    monitor sp_rbv;
double i_meas;        assign i_meas       to "{SUP}current_{CH}";          monitor i_meas;
short  out_sp;        assign out_sp       to "{SUP}enable_output_{CH}:SP";
short  out_rbv;       assign out_rbv      to "{SUP}enable_output_{CH}";    monitor out_rbv;
short  fault_rbv;     assign fault_rbv    to "{SUP}fault_{CH}";            monitor fault_rbv;
short  panel_rbv;     assign panel_rbv    to "{SUP}panel_off_{CH}";        monitor panel_rbv;
short  ilk_rbv;       assign ilk_rbv      to "{SUP}interlock_{CH}";        monitor ilk_rbv;
short  coil_sp;       assign coil_sp      to "{PLC}do_ch{COIL}:SP";
short  coil_rbv;      assign coil_rbv     to "{PLC}do_ch{COIL}";           monitor coil_rbv;

/* step (state_CH) values, the mbbo's states in order: 0 idle, 1 zeroing, 2 output_off,
   3 checking, 4 switching, 5 output_on, 6 setting, 7 aborted, 8 settling, 9 output_change,
   10 relay_unknown */

double target;        /* the signed value being set */
short  want_coil;
short  last_coil;     /* the coil readback the program last accepted */
short  was_on;        /* the output's state when the sequence began */
short  want_out;
int    ok;            /* the last write's outcome (CA completion) */
int    stale;         /* the fresh read before the coil write failed */
int    out_ok;        /* at a reset: the output's readback trusted now (its state known, whatever it is) */
int    coil_ok;       /* reset_check: the coil readback, read again, is trusted */
double t0;            /* when this step began */
double since;         /* when |I| first read under the threshold in this hold; < 0: not yet */
double age_i, age_o;
char   reason[40];
int    saved;         /* at start, what STATE/emq_CH.state said: 0 no STATE, 1 clean, 2 dirty sequence,
                         3 dirty latched, 4 no file, 5 anything else (state_read) */
int    saved_coil;    /* at start: the coil a clean file names */
int    unsaved;       /* the last state-file write failed */

%{
static int sign_of(short coil, short neg) { return coil == neg ? -1 : 1; }
static double now_s(void)
{
    epicsTimeStamp t;
    epicsTimeGetCurrent(&t);
    return t.secPastEpoch + t.nsec * 1e-9;
}
static double age_of(epicsTimeStamp ts)
{
    epicsTimeStamp t;
    epicsTimeGetCurrent(&t);
    return epicsTimeDiffInSeconds(&t, &ts);
}

/* The restart state file, STATE/emq_CH.state. An empty or missing STATE: no file (ST_NONE). */
/* state_read's answers; the SNL code compares the numbers (see `saved`). */
enum { ST_NONE = 0, ST_CLEAN = 1, ST_SEQUENCE = 2, ST_LATCHED = 3, ST_MISSING = 4, ST_BAD = 5 };
static int state_path(const char *dir, const char *ch, char *path, size_t n)
{
    if (!dir || !*dir || !ch || !*ch) return 0;
    return snprintf(path, n, "%s/emq_%s.state", dir, ch) < (int)n;
}
/* Write text as the whole file: a temporary file, fsync'd, renamed over it, the directory fsync'd.
   A kill at any point leaves either the old file or the new one. 0 on success (or no STATE). */
static int state_write(const char *dir, const char *ch, const char *text)
{
    char path[256], tmp[264];
    int fd, err = 0;
    size_t len = strlen(text);
    if (!dir || !*dir) return 0;
    if (!state_path(dir, ch, path, sizeof path)) return ENAMETOOLONG;
    snprintf(tmp, sizeof tmp, "%s.tmp", path);
    fd = open(tmp, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0) return errno ? errno : EIO;
    if (write(fd, text, len) != (ssize_t)len || fsync(fd) != 0) err = errno ? errno : EIO;
    if (close(fd) != 0 && !err) err = errno ? errno : EIO;
    if (!err && rename(tmp, path) != 0) err = errno ? errno : EIO;
    if (err) { unlink(tmp); return err; }
    fd = open(dir, O_RDONLY);
    if (fd < 0) return errno ? errno : EIO;
    if (fsync(fd) != 0) err = errno ? errno : EIO;
    close(fd);
    return err;
}
static int state_clean(const char *dir, const char *ch, int coil)
{
    char text[32];
    snprintf(text, sizeof text, "clean coil=%d\n", coil ? 1 : 0);
    return state_write(dir, ch, text);
}
/* What the file says; anything but these exact lines is ST_BAD. */
static int state_read(const char *dir, const char *ch, int *coil)
{
    char path[256], buf[64];
    int fd;
    ssize_t n;
    if (!dir || !*dir) return ST_NONE;
    if (!state_path(dir, ch, path, sizeof path)) return ST_BAD;
    fd = open(path, O_RDONLY);
    if (fd < 0) return errno == ENOENT ? ST_MISSING : ST_BAD;
    n = read(fd, buf, sizeof buf - 1);
    close(fd);
    if (n < 0) return ST_BAD;
    buf[n] = 0;
    if (strcmp(buf, "clean coil=0\n") == 0) { *coil = 0; return ST_CLEAN; }
    if (strcmp(buf, "clean coil=1\n") == 0) { *coil = 1; return ST_CLEAN; }
    if (strcmp(buf, "dirty sequence\n") == 0) return ST_SEQUENCE;
    if (strcmp(buf, "dirty latched\n") == 0) return ST_LATCHED;
    return ST_BAD;
}
}%

ss polarity {
    /* Nothing is written at start. A clean state file waits for the coil's readback; anything else latches. */
    state start {
        entry {
            busy = 1;  pvPut(busy, SYNC);
            strcpy(reason, "restarted");
            efClear(reset_ev);
            saved_coil = 0;
            saved = state_read(macValueGet("STATE"), macValueGet("CH"), &saved_coil);
        }
        when (saved == 1) {                   /* clean */
            step = 10; pvPut(step, SYNC);
            strcpy(msg, "restarted: reading the relay"); pvPut(msg, SYNC);
        } state start_check
        when () {
            if (saved == 0) strcpy(msg, "restarted: reset to resume");
            else if (saved == 2) strcpy(msg, "restarted mid-sequence: reset");
            else if (saved == 3) strcpy(msg, "restarted while latched: reset");
            else if (saved == 4) strcpy(msg, "restarted, no saved state: reset");
            else strcpy(msg, "restarted, state unreadable: reset");
        } state start_latch
    }

    /* The coil's readback read again (pvGet, 2 s), as at a reset, every half second until it is trusted. */
    state start_check {
        when (delay(0.5)) {
            coil_ok = pvConnected(coil_rbv) && pvGet(coil_rbv, SYNC, 2.0) == pvStatOK
                      && pvConnected(coil_rbv) && pvSeverity(coil_rbv) < pvSevrMAJOR;
        } state start_judge
    }

    state start_judge {
        when (coil_ok && coil_rbv == saved_coil) {
            efClear(sp_ev); efClear(out_ev);
            last_coil = coil_rbv;
            step = 0;  pvPut(step, SYNC);
            busy = 0;  pvPut(busy, SYNC);
            strcpy(msg, "restarted: idle, as left"); pvPut(msg, SYNC);
        } state idle
        when (coil_ok) {
            strcpy(msg, "restarted, relay moved: reset");
        } state start_latch
        when () {} state start_check
    }

    /* msg is set. The file says latched from here on, so a second restart before the reset latches too. */
    state start_latch {
        entry {
            efClear(reset_ev);
            if (saved != 0) unsaved = state_write(macValueGet("STATE"), macValueGet("CH"), "dirty latched\n");
            step = 7;  pvPut(step, SYNC);
            busy = 1;  pvPut(busy, SYNC);
            pvPut(msg, SYNC);
        }
        when () {} state aborted
    }

    state aborted {
        when (efTestAndClear(reset_ev) && reset) {
            reset = 0; pvPut(reset, SYNC);
        } state reset_check
    }

    /* A reset is taken only with the relay's coil readback trusted now: connected, read again
     * (pvGet, 2 s) and below MAJOR. Otherwise last_coil would be a guess (0 after a start with
     * plctest1 down), and the coil's real value, once it returned, would read as a moved relay
     * and abort under load. The coil readback posts on change only, so its time stamp is not an
     * age: the read itself, and its severity, are the check. */
    state reset_check {
        entry {
            coil_ok = pvConnected(coil_rbv) && pvGet(coil_rbv, SYNC, 2.0) == pvStatOK
                      && pvConnected(coil_rbv) && pvSeverity(coil_rbv) < pvSevrMAJOR;
            out_ok = pvConnected(out_rbv) && pvSeverity(out_rbv) < pvSevrMAJOR;   /* its state known now */
        }
        when (!out_ok) {
            sprintf(msg, "%.22s; reset: output?", reason); pvPut(msg, SYNC);
        } state aborted
        when (coil_ok) {
            efClear(sp_ev); efClear(out_ev);
            last_coil = coil_rbv;
            unsaved = state_clean(macValueGet("STATE"), macValueGet("CH"), last_coil);
            step = 0;  pvPut(step, SYNC);
            busy = 0;  pvPut(busy, SYNC);
            strcpy(msg, unsaved ? "reset; unsaved: a restart latches" : "reset"); pvPut(msg, SYNC);
        } state idle
        when () {
            sprintf(msg, "%.22s; reset: relay?", reason); pvPut(msg, SYNC);
        } state aborted
    }

    state idle {
        when (efTestAndClear(reset_ev)) {             /* refused by access security; consumed */
            if (reset) { reset = 0; pvPut(reset, SYNC); }
        } state idle
        when (!(pvConnected(coil_rbv) && pvSeverity(coil_rbv) < pvSevrMAJOR)) {
            busy = 1;  pvPut(busy, SYNC);
            step = 10; pvPut(step, SYNC);
            strcpy(msg, "relay unknown: readback lost"); pvPut(msg, SYNC);
        } state relay_unknown
        when (coil_rbv != last_coil) {
            sprintf(reason, "relay moved: coil %d", coil_rbv);
        } state abort
        when (efTestAndClear(out_ev)) {
            busy = 1;  pvPut(busy, SYNC);
            efClear(sp_ev);
            want_out = out_req ? 1 : 0;
        } state output_change
        when (efTestAndClear(sp_ev)) {
            busy = 1;  pvPut(busy, SYNC);              /* first: the next put is refused */
            efClear(out_ev);
            target = sp;
        } state decide
    }

    /* The coil's readback is untrusted while idle: the output is not touched. */
    state relay_unknown {
        when (efTestAndClear(reset_ev)) {
            if (reset) { reset = 0; pvPut(reset, SYNC); }
        } state relay_unknown
        when (pvConnected(coil_rbv) && pvSeverity(coil_rbv) < pvSevrMAJOR && coil_rbv == last_coil) {
            efClear(sp_ev); efClear(out_ev);
            step = 0;  pvPut(step, SYNC);
            busy = 0;  pvPut(busy, SYNC);
            strcpy(msg, "relay readback back, unchanged"); pvPut(msg, SYNC);
        } state idle
        when (pvConnected(coil_rbv) && pvSeverity(coil_rbv) < pvSevrMAJOR && coil_rbv != last_coil) {
            strcpy(reason, "relay moved, unknown");
        } state abort
    }

    /* Nothing has been written yet. With the output's readback untrusted, an ON request is refused and touches
       nothing; an OFF request is sent all the same, since it is what the operator asked for, and not waited on
       ("off sent, readback lost": the operator reads the output when its readback is back). */
    state output_change {
        when (!want_out && !(pvConnected(out_rbv) && pvSeverity(out_rbv) < pvSevrMAJOR)) {
            out_sp = 0;
            pvPut(out_sp, SYNC);
            strcpy(msg, "off sent, readback lost"); pvPut(msg, SYNC);
            efClear(sp_ev); efClear(out_ev);
            busy = 0;  pvPut(busy, SYNC);
        } state idle
        when (!(pvConnected(out_rbv) && pvSeverity(out_rbv) < pvSevrMAJOR)) {
            strcpy(msg, "refused: output readback lost"); pvPut(msg, SYNC);
            efClear(sp_ev); efClear(out_ev);
            busy = 0;  pvPut(busy, SYNC);
        } state idle
        when () {
            step = 9;  pvPut(step, SYNC);
            out_sp = want_out;
            ok = (pvPut(out_sp, SYNC) == pvStatOK);
            t0 = now_s();
        } state output_change_wait
    }

    state output_change_wait {
        when (!ok) { strcpy(reason, "output write failed"); } state abort
        when (!(pvConnected(out_rbv) && pvSeverity(out_rbv) < pvSevrMAJOR)) {
            strcpy(reason, "output readback lost");
        } state abort
        when (!(pvConnected(coil_rbv) && pvSeverity(coil_rbv) < pvSevrMAJOR) || coil_rbv != last_coil) {
            strcpy(reason, "relay moved or lost");
        } state abort
        when (out_rbv == want_out) {
            sprintf(msg, "output %s", want_out ? "on" : "off"); pvPut(msg, SYNC);
            efClear(sp_ev); efClear(out_ev);
            step = 0;  pvPut(step, SYNC);
            busy = 0;  pvPut(busy, SYNC);
        } state idle
        when (now_s() - t0 > out_timeout) { strcpy(reason, "output did not follow"); } state abort
        when (delay(0.1)) {} state output_change_wait
    }

    /* Nothing has been written yet: a readback the program cannot trust refuses the put and touches nothing (an
       untrusted relay readback then takes idle to relay_unknown, as it would have anyway). These were aborts, which
       turn the output off: a put that slipped in while this IOC's channel to a restarted unit IOC was still coming
       back, when the client's access rule already saw the readback, ended as an output switched off under current
       (geecs-epics, fake bench partners-starting, 2026-12-08). */
    state decide {
        when (!(pvConnected(coil_rbv) && pvSeverity(coil_rbv) < pvSevrMAJOR)) {
            strcpy(msg, "refused: relay readback lost"); pvPut(msg, SYNC);
            efClear(sp_ev); efClear(out_ev);
            busy = 0;  pvPut(busy, SYNC);
        } state idle
        when (!(pvConnected(out_rbv) && pvSeverity(out_rbv) < pvSevrMAJOR)) {
            strcpy(msg, "refused: output readback lost"); pvPut(msg, SYNC);
            efClear(sp_ev); efClear(out_ev);
            busy = 0;  pvPut(busy, SYNC);
        } state idle
        when (!(pvConnected(i_meas) && pvSeverity(i_meas) < pvSevrMAJOR)) {
            strcpy(msg, "refused: current readback lost"); pvPut(msg, SYNC);
            efClear(sp_ev); efClear(out_ev);
            busy = 0;  pvPut(busy, SYNC);
        } state idle
        when (!pvConnected(imax) || !pvConnected(threshold) || !pvConnected(hold) || !pvConnected(settle)
              || !pvConnected(zero_timeout) || !pvConnected(out_timeout) || !pvConnected(coil_timeout)) {
            strcpy(msg, "refused: a named value is missing"); pvPut(msg, SYNC);
            efClear(sp_ev); efClear(out_ev);
            busy = 0;  pvPut(busy, SYNC);
        } state idle
        when (!(fabs(target) <= imax)) {
            sprintf(msg, "refused: %.3f A outside +-%.0f", target, imax); pvPut(msg, SYNC);
            efClear(sp_ev); efClear(out_ev);
            busy = 0;  pvPut(busy, SYNC);
        } state idle
        when ((target == 0.0 || (target > 0) == (sign_of(coil_rbv, neg_coil) > 0)) && out_rbv == 0 && target != 0.0) {
            strcpy(msg, "refused: output is off"); pvPut(msg, SYNC);
            efClear(sp_ev); efClear(out_ev);
            busy = 0;  pvPut(busy, SYNC);
        } state idle
        when (target == 0.0 || (target > 0) == (sign_of(coil_rbv, neg_coil) > 0)) {
            sp_raw = fabs(target);
            ok = (pvPut(sp_raw, SYNC) == pvStatOK);
            t0 = now_s();
        } state direct_wait
        when () {
            /* Before the sequence's first write: from here a restart latches until its clean end. */
            unsaved = state_write(macValueGet("STATE"), macValueGet("CH"), "dirty sequence\n");
        } state sequence_start
    }

    state sequence_start {
        when (unsaved) {
            sprintf(msg, "refused: state file (errno %d)", unsaved); pvPut(msg, SYNC);
            efClear(sp_ev); efClear(out_ev);
            busy = 0;  pvPut(busy, SYNC);
        } state idle
        when () {
            want_coil = (target < 0) ? neg_coil : 1 - neg_coil;
            was_on = out_rbv;
            step = 1;  pvPut(step, SYNC);
            sp_raw = 0.0;
            ok = (pvPut(sp_raw, SYNC) == pvStatOK);
            t0 = now_s();
            since = -1;
        } state zeroing
    }

    /* A same-sign set: report the unit's own programmed current, not the CA completion. */
    state direct_wait {
        when (!ok) {
            sprintf(msg, "unit refused %.3f A", fabs(target)); pvPut(msg, SYNC);
            efClear(sp_ev); efClear(out_ev);
            busy = 0;  pvPut(busy, SYNC);
        } state idle
        when (fabs(sp_rbv - fabs(target)) < 0.0005 && pvConnected(sp_rbv) && pvSeverity(sp_rbv) < pvSevrMAJOR) {
            sprintf(msg, "set %.3f A", target); pvPut(msg, SYNC);
            efClear(sp_ev); efClear(out_ev);
            busy = 0;  pvPut(busy, SYNC);
        } state idle
        when (now_s() - t0 > out_timeout) {
            sprintf(msg, "unit did not read back %.3f A", fabs(target)); pvPut(msg, SYNC);
            efClear(sp_ev); efClear(out_ev);
            busy = 0;  pvPut(busy, SYNC);
        } state idle
        when (delay(0.1)) {} state direct_wait
    }

    state zeroing {
        when (!ok) { strcpy(reason, "write 0 A failed"); } state abort
        when (!(pvConnected(i_meas) && pvSeverity(i_meas) < pvSevrMAJOR)) {
            strcpy(reason, "current readback lost");
        } state abort
        when (!(pvConnected(out_rbv) && pvSeverity(out_rbv) < pvSevrMAJOR)) {
            strcpy(reason, "output readback lost");
        } state abort
        when (was_on && out_rbv == 0) {
            strcpy(reason, "output off by another");
        } state abort
        when (!(pvConnected(coil_rbv) && pvSeverity(coil_rbv) < pvSevrMAJOR) || coil_rbv != last_coil) {
            strcpy(reason, "relay moved or lost");
        } state abort
        when (now_s() - t0 > zero_timeout) {
            sprintf(reason, "I stuck: %.3g A", i_meas);
        } state abort
        when (since >= 0 && fabs(i_meas) < threshold && now_s() - since >= hold) {
            ok = 1;
            if (was_on) {
                step = 2;  pvPut(step, SYNC);
                out_sp = 0;
                ok = (pvPut(out_sp, SYNC) == pvStatOK);
            }
            t0 = now_s();
        } state output_off
        when (delay(0.1)) {
            if (fabs(i_meas) < threshold) {
                if (since < 0) since = now_s();
            } else {
                since = -1;
            }
        } state zeroing
    }

    state output_off {
        when (!ok) { strcpy(reason, "off write failed"); } state abort
        when (!(pvConnected(out_rbv) && pvSeverity(out_rbv) < pvSevrMAJOR)) {
            strcpy(reason, "output readback lost");
        } state abort
        when (!(pvConnected(coil_rbv) && pvSeverity(coil_rbv) < pvSevrMAJOR) || coil_rbv != last_coil) {
            strcpy(reason, "relay moved or lost");
        } state abort
        when (out_rbv == 0) {
            step = 3;  pvPut(step, SYNC);
            t0 = now_s();
            since = -1;
        } state checking
        when (now_s() - t0 > out_timeout) { strcpy(reason, "output not read off"); } state abort
        when (delay(0.1)) {} state output_off
    }

    state checking {
        when (!(pvConnected(i_meas) && pvSeverity(i_meas) < pvSevrMAJOR)) {
            strcpy(reason, "current readback lost");
        } state abort
        when (!(pvConnected(out_rbv) && pvSeverity(out_rbv) < pvSevrMAJOR) || out_rbv != 0) {
            strcpy(reason, "output not off");
        } state abort
        when (!(pvConnected(coil_rbv) && pvSeverity(coil_rbv) < pvSevrMAJOR) || coil_rbv != last_coil) {
            strcpy(reason, "relay moved or lost");
        } state abort
        when (now_s() - t0 > zero_timeout) {
            sprintf(reason, "I at off: %.3g A", i_meas);
        } state abort
        when (since >= 0 && fabs(i_meas) < threshold && now_s() - since >= hold) {
            /* A fresh read of what the coil write depends on, stamped within 2.5 s. */
            stale = 0;
            if (pvGet(i_meas, SYNC, 2.0) != pvStatOK || pvGet(out_rbv, SYNC, 2.0) != pvStatOK) {
                stale = 1;
            } else {
                age_i = age_of(pvTimeStamp(i_meas));
                age_o = age_of(pvTimeStamp(out_rbv));
                if (age_i > 2.5 || age_o > 2.5 || pvSeverity(i_meas) >= pvSevrMAJOR
                    || pvSeverity(out_rbv) >= pvSevrMAJOR || fabs(i_meas) >= threshold || out_rbv != 0) {
                    stale = 1;
                }
            }
            ok = 1;
            if (!stale) {
                step = 4;  pvPut(step, SYNC);
                coil_sp = want_coil;
                ok = (pvPut(coil_sp, SYNC) == pvStatOK);
            }
            t0 = now_s();
        } state switching
        when (delay(0.1)) {
            if (fabs(i_meas) < threshold) {
                if (since < 0) since = now_s();
            } else {
                since = -1;
            }
        } state checking
    }

    state switching {
        when (stale) { strcpy(reason, "readback stale at coil"); } state abort
        when (!ok) { strcpy(reason, "coil write failed"); } state abort
        when (!(pvConnected(coil_rbv) && pvSeverity(coil_rbv) < pvSevrMAJOR)) {
            strcpy(reason, "relay readback lost");
        } state abort
        when (!(pvConnected(out_rbv) && pvSeverity(out_rbv) < pvSevrMAJOR) || out_rbv != 0) {
            strcpy(reason, "output not off");
        } state abort
        when (coil_rbv == want_coil) {
            last_coil = coil_rbv;
            step = 8;  pvPut(step, SYNC);
            t0 = now_s();
        } state settling
        when (now_s() - t0 > coil_timeout) { strcpy(reason, "coil did not read back"); } state abort
        when (delay(0.1)) {} state switching
    }

    state settling {
        when (!(pvConnected(coil_rbv) && pvSeverity(coil_rbv) < pvSevrMAJOR) || coil_rbv != want_coil) {
            strcpy(reason, "relay moved or lost");
        } state abort
        when (!(pvConnected(i_meas) && pvSeverity(i_meas) < pvSevrMAJOR)) {
            strcpy(reason, "current readback lost");
        } state abort
        when (!(pvConnected(out_rbv) && pvSeverity(out_rbv) < pvSevrMAJOR) || out_rbv != 0) {
            strcpy(reason, "output not off");
        } state abort
        when (now_s() - t0 >= settle && was_on
              && !(pvConnected(fault_rbv) && pvSeverity(fault_rbv) < pvSevrINVALID && fault_rbv == 0
                   && pvConnected(panel_rbv) && pvSeverity(panel_rbv) < pvSevrINVALID && panel_rbv == 0
                   && pvConnected(ilk_rbv) && pvSeverity(ilk_rbv) < pvSevrINVALID && ilk_rbv == 0)) {
            strcpy(reason, "unit fault/panel/ilk");
        } state abort
        when (now_s() - t0 >= settle) {
            ok = 1;
            if (was_on) {
                step = 5;  pvPut(step, SYNC);
                out_sp = 1;
                ok = (pvPut(out_sp, SYNC) == pvStatOK);
            }
            t0 = now_s();
        } state output_on
        when (delay(0.1)) {} state settling
    }

    state output_on {
        when (!ok) { strcpy(reason, "output on write failed"); } state abort
        when (!(pvConnected(out_rbv) && pvSeverity(out_rbv) < pvSevrMAJOR)) {
            strcpy(reason, "output readback lost");
        } state abort
        when (!(pvConnected(coil_rbv) && pvSeverity(coil_rbv) < pvSevrMAJOR) || coil_rbv != want_coil) {
            strcpy(reason, "relay moved or lost");
        } state abort
        when (out_rbv == was_on) {
            step = 6;  pvPut(step, SYNC);
            sp_raw = fabs(target);
            ok = (pvPut(sp_raw, SYNC) == pvStatOK);
            t0 = now_s();
        } state setting
        when (now_s() - t0 > out_timeout) { strcpy(reason, "output did not read on"); } state abort
        when (delay(0.1)) {} state output_on
    }

    state setting {
        when (!ok) { strcpy(reason, "write of |I| failed"); } state abort
        when (!(pvConnected(coil_rbv) && pvSeverity(coil_rbv) < pvSevrMAJOR) || coil_rbv != want_coil) {
            strcpy(reason, "relay moved or lost");
        } state abort
        when (was_on && !(pvConnected(out_rbv) && pvSeverity(out_rbv) < pvSevrMAJOR && out_rbv == 1)) {
            strcpy(reason, "output off by another");
        } state abort
        when (fabs(sp_rbv - fabs(target)) < 0.0005 && pvConnected(sp_rbv) && pvSeverity(sp_rbv) < pvSevrMAJOR) {
            unsaved = state_clean(macValueGet("STATE"), macValueGet("CH"), want_coil);
            if (unsaved) strcpy(msg, "done; unsaved: a restart latches");
            else sprintf(msg, "polarity %s, %.3f A%s", target < 0 ? "neg" : "pos", target, was_on ? "" : ", off");
            pvPut(msg, SYNC);
            efClear(sp_ev); efClear(out_ev);       /* a put that slipped in during the sequence is dropped */
            step = 0;  pvPut(step, SYNC);
            busy = 0;  pvPut(busy, SYNC);
        } state idle
        when (now_s() - t0 > out_timeout) { strcpy(reason, "unit did not take |I|"); } state abort
        when (delay(0.1)) {} state setting
    }

    /* An abort leaves the unit and the relay as they are (the maintainer, 2026-12-08: "just leave things as is and let
       the operator fix what needs to be fixed"): it writes nothing, latches, and says why. Until 2026.12.1b2 it put the
       output off, under whatever current flowed, and retried every 2 s until the output read off. */
    state abort {
        entry {
            efClear(reset_ev);                     /* only a reset after this abort clears it */
            unsaved = state_write(macValueGet("STATE"), macValueGet("CH"), "dirty latched\n");   /* a restart keeps the latch */
            sprintf(msg, "ABORT %.22s%s", reason, unsaved ? "; unsaved" : ""); pvPut(msg, SYNC);   /* a restart would not latch */
            step = 7;  pvPut(step, SYNC);
            busy = 1;  pvPut(busy, SYNC);          /* puts stay refused until reset */
        }
        when () {} state aborted
    }
}
