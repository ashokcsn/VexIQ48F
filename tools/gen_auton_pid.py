"""Generate the PID versions of the 478F autonomous program.

Outputs (in ../src):
  * Auton-478F-PID.iqblocks : VEXcode IQ Blocks project (2nd gen brain)
  * Auton-478F-PID.iqpython : VEXcode IQ Python project wrapping Auton-478F-PID.py

Block types / field names were taken from the VEXcode IQ 4.x block registry
(iq_sensing_position_of_motor, iq_motion_set_motor_position,
iq_sensing_rotation_of_gyro + BrainInertial, iq_operator_function, ...).

Run:  python tools/gen_auton_pid.py
"""
import itertools
import json
import os
import xml.dom.minidom
from xml.sax.saxutils import escape

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(ROOT, "src")

_ids = itertools.count(1)


def nid(prefix="b"):
    return "%s%04d" % (prefix, next(_ids))


# ------------------------------------------------------------------ variables
VARIABLES = [
    # existing parameters
    ("v_t", "AutonDurationSec", 60),
    ("v_x", "DriveDistIn", 24),
    ("v_y", "TurnAngleDeg", 5),
    ("v_pick", "MoveBeforePickIn", 0.8),
    ("v_pick_to", "MoveBeforePickTimeoutSec", 0.4),
    ("v_ground", "ClawAboveGroundDeg", 70),
    ("v_lift", "ClawMotorMoveDeg", 350),
    ("v_wind", "CataWindTime", 2.5),
    ("v_throw", "CataThrowTimeSec", 1),
    ("v_w_preclamp", "WaitBeforeClampSec", 0.2),
    ("v_w_clamp", "WaitClampSettleSec", 0.5),
    ("v_w_drop", "WaitDropSettleSec", 0.2),
    ("v_w_settle", "WaitAtLoadingZoneSec", 0.2),
    # drive geometry
    ("v_wheel", "WheelTravelMM", 200),
    ("v_ratio", "DriveGearRatio", 2.5),
    ("v_cal", "DriveCalibration", 1),
    # drive PID tuning
    ("v_dkp", "DriveKp", 6),
    ("v_dki", "DriveKi", 0),
    ("v_dkd", "DriveKd", 0.5),
    ("v_dmax", "DriveMaxSpeedPct", 80),
    ("v_dmin", "DriveMinSpeedPct", 8),
    ("v_dslew", "DriveSlewPctPerLoop", 6),
    ("v_dtol", "DriveToleranceIn", 0.25),
    ("v_dizone", "DriveIntegralZoneIn", 3),
    ("v_dto", "DriveTimeoutSec", 3),
    ("v_hkp", "HeadingKp", 2),
    ("v_hmax", "HeadingMaxCorrectionPct", 30),
    # turn PID tuning
    ("v_tkp", "TurnKp", 1.2),
    ("v_tki", "TurnKi", 0),
    ("v_tkd", "TurnKd", 0.08),
    ("v_tmax", "TurnMaxSpeedPct", 60),
    ("v_tmin", "TurnMinSpeedPct", 6),
    ("v_ttol", "TurnToleranceDeg", 1),
    ("v_tizone", "TurnIntegralZoneDeg", 10),
    ("v_tto", "TurnTimeoutSec", 1.5),
    ("v_settle", "PidSettleSec", 0.1),
    ("v_dt", "PidLoopSec", 0.01),
    # internal working variables (no default set by user)
    ("v_inpd", "DriveInPerMotorDeg", None),
    ("v_target_rot", "TargetRotation", None),
    ("v_ptarget", "PidTargetIn", None),
    ("v_pto", "PidTimeoutSec", None),
    ("v_pstart", "PidStartTime", None),
    ("v_perr", "PidError", None),
    ("v_pprev", "PidPrevError", None),
    ("v_pint", "PidIntegral", None),
    ("v_pder", "PidDerivative", None),
    ("v_pspeed", "PidSpeed", None),
    ("v_plast", "PidLastSpeed", None),
    ("v_psettled", "PidSettledSec", None),
    ("v_pdone", "PidDone", None),
    ("v_herr", "HeadingError", None),
    ("v_hcorr", "HeadingCorrection", None),
]
VID = {name: vid for vid, name, _ in VARIABLES}


# ------------------------------------------------------------- XML helpers
def field(name, text, extra=""):
    return '<field name="%s"%s>%s</field>' % (name, extra, escape(str(text)))


def shadow(stype, num="0"):
    return '<shadow type="%s" id="%s">%s</shadow>' % (stype, nid("s"), field("NUM", num))


def value(name, expr=None, stype="math_number", default="0"):
    """A value input with a shadow, optionally covered by an expression block."""
    if isinstance(expr, (int, float)):
        return '<value name="%s">%s</value>' % (name, shadow(stype, fmt(expr)))
    return '<value name="%s">%s%s</value>' % (name, shadow(stype, default), expr or "")


def fmt(n):
    return ("%g" % n) if isinstance(n, float) else str(n)


def var(name):
    return '<block type="iq_variables_variable" id="%s">%s</block>' % (
        nid(), field("VARIABLE", name, ' id="%s"' % VID[name]))


def V(x):
    """Expression: variable name (str), number, or already-built block."""
    if isinstance(x, (int, float)):
        return x
    if x.startswith("<"):
        return x
    return var(x)


def math(op, a, b):
    return '<block type="iq_operator_math" id="%s">%s%s%s</block>' % (
        nid(), field("MATH", op), value("NUM1", V(a)), value("NUM2", V(b)))


def add(a, b):
    return math("+", a, b)


def sub(a, b):
    return math("-", a, b)


def mul(a, b):
    return math("*", a, b)


def div(a, b):
    return math("/", a, b)


def absf(a):
    return '<block type="iq_operator_function" id="%s">%s%s</block>' % (
        nid(), field("OPERATOR", "abs"), value("NUM", V(a)))


def cmp(op, a, b):
    return '<block type="iq_operator_comparison" id="%s">%s%s%s</block>' % (
        nid(), field("COMPARISON", op),
        value("NUM1", V(a), "math_number_string"), value("NUM2", V(b), "math_number_string"))


def and_(a, b):
    return '<block type="iq_operator_and_or" id="%s"><value name="OPERAND1">%s</value>%s<value name="OPERAND2">%s</value></block>' % (
        nid(), a, field("CHECK", "and"), b)


def motor_pos(m):
    return '<block type="iq_sensing_position_of_motor" id="%s">%s%s</block>' % (
        nid(), field("MOTOR", m), field("UNITS", "deg"))


def gyro_rot():
    return '<block type="iq_sensing_rotation_of_gyro" id="%s">%s</block>' % (nid(), field("GYRO", "BrainInertial"))


def timer():
    return '<block type="iq_sensing_timer_value" id="%s"></block>' % nid()


# ---- statements: each returns (open_xml, close_xml) so they can be chained
def stmt(type_, inner=""):
    return ('<block type="%s" id="%s">%s' % (type_, nid(), inner), "</block>")


def chain(stmts):
    """Join statement tuples with <next> nesting."""
    if not stmts:
        return ""
    out = ""
    closes = []
    for i, (o, c) in enumerate(stmts):
        if i > 0:
            out += "<next>"
            closes.append("</next>")
        out += o
        closes.append(c)
    return out + "".join(reversed(closes))


def setvar(name, expr):
    return stmt("iq_variables_set_variable",
                field("VARIABLE", name, ' id="%s"' % VID[name]) + value("VALUE", V(expr), "math_number_string"))


def wait(expr):
    return stmt("iq_control_wait", value("DURATION", V(expr), "math_positive_number"))


def if_then(cond, body):
    return stmt("iq_control_if_then",
                '<value name="CONDITION">%s</value><statement name="SUBSTACK">%s</statement>' % (cond, chain(body)))


def repeat_until(cond, body):
    return stmt("iq_control_repeat_until",
                '<value name="CONDITION">%s</value><statement name="SUBSTACK">%s</statement>' % (cond, chain(body)))


def call(proccode, protoid):
    return stmt("procedures_call",
                '<mutation xmlns="http://www.w3.org/1999/xhtml" proccode="%s" proceduredefid="%s" argumentids="[]" warp="false"></mutation>' % (proccode, protoid))


def set_motor_pos(m, deg=0):
    return stmt("iq_motion_set_motor_position", field("MOTOR", m) + field("UNITS", "deg") + value("DEGS", deg))


def set_motor_vel(m, expr):
    return stmt("iq_motion_set_motor_velocity", field("MOTOR", m) + field("UNITS", "pct") + value("VELOCITY", V(expr)))


def spin(m, d="fwd"):
    return stmt("iq_motion_spin", field("MOTOR", m) + field("DIRECTION", d))


def spin_for(m, d, expr):
    return stmt("iq_motion_spin_for", field("MOTOR", m) + field("DIRECTION", d) + field("UNITS", "deg")
                + field("anddontwait_mutator", "false") + value("AMOUNT", V(expr)))


def stop_motor(m):
    return stmt("iq_motion_stop_motor", field("MOTOR", m))


def set_stopping(m, mode):
    return stmt("iq_motion_set_motor_stopping", field("MOTOR", m) + field("MODE", mode))


def set_torque(m, pct):
    return stmt("iq_motion_set_motor_torque", field("MOTOR", m) + value("TORQUE", pct))


def cylinder(state):
    return stmt("iq_motion_pneumatics_cylinder", field("PNEUMATIC", "Claw_Grab") + field("CYLINDER", "cylinder1") + field("STATE", state))


def compressor(state):
    return stmt("iq_motion_pneumatics_compressor", field("PNEUMATIC", "Claw_Grab") + field("STATE", state))


def procedure(defid, protoid, proccode, x, y, body):
    head = ('<block type="procedures_definition" id="%s" x="%d" y="%d"><statement name="custom_block">'
            '<shadow type="procedures_prototype" id="%s"><mutation xmlns="http://www.w3.org/1999/xhtml" proccode="%s" '
            'proceduredefid="%s" argumentids="[]" argumentnames="[]" argumentdefaults="[]" argumenttypes="[]" warp="false">'
            '</mutation></shadow></statement>') % (defid, x, y, protoid, proccode, protoid)
    inner = chain(body)
    return head + ("<next>%s</next>" % inner if inner else "") + "</block>"


def hat_when_started(x, y, body):
    return '<block type="iq_events_when_started" id="start_auton" x="%d" y="%d"><next>%s</next></block>' % (x, y, chain(body))


# ------------------------------------------------------------ PID pieces
def clamp_stmts(name, limit_var):
    return [
        if_then(cmp(">", name, limit_var), [setvar(name, limit_var)]),
        if_then(cmp("<", name, sub(0, limit_var)), [setvar(name, sub(0, limit_var))]),
    ]


def integral_stmts(zone_var):
    return [
        if_then(cmp("<", absf("PidError"), zone_var),
                [setvar("PidIntegral", add("PidIntegral", mul("PidError", "PidLoopSec")))]),
        if_then(cmp(">=", absf("PidError"), zone_var), [setvar("PidIntegral", 0)]),
    ]


def min_speed_stmts(tol_var, min_var):
    return [
        if_then(and_(cmp(">", absf("PidError"), tol_var), cmp("<", absf("PidSpeed"), min_var)), [
            if_then(cmp(">", "PidError", 0), [setvar("PidSpeed", min_var)]),
            if_then(cmp("<", "PidError", 0), [setvar("PidSpeed", sub(0, min_var))]),
        ]),
    ]


def settle_stmts(tol_var):
    return [
        if_then(cmp("<", absf("PidError"), tol_var),
                [setvar("PidSettledSec", add("PidSettledSec", "PidLoopSec"))]),
        if_then(cmp(">=", absf("PidError"), tol_var), [setvar("PidSettledSec", 0)]),
        if_then(cmp(">=", "PidSettledSec", "PidSettleSec"), [setvar("PidDone", 1)]),
        if_then(cmp(">", sub(timer(), "PidStartTime"), "PidTimeoutSec"), [setvar("PidDone", 1)]),
    ]


def pid_drive_body():
    loop = [
        setvar("PidError", sub("PidTargetIn",
                               mul(div(add(motor_pos("LeftDrive"), motor_pos("RightDrive")), 2), "DriveInPerMotorDeg"))),
        *integral_stmts("DriveIntegralZoneIn"),
        setvar("PidDerivative", div(sub("PidError", "PidPrevError"), "PidLoopSec")),
        setvar("PidPrevError", "PidError"),
        setvar("PidSpeed", add(add(mul("DriveKp", "PidError"), mul("DriveKi", "PidIntegral")),
                               mul("DriveKd", "PidDerivative"))),
        *clamp_stmts("PidSpeed", "DriveMaxSpeedPct"),
        *min_speed_stmts("DriveToleranceIn", "DriveMinSpeedPct"),
        # slew-rate limit (soft start): |speed| may grow by at most DriveSlewPctPerLoop per loop
        if_then(cmp(">", absf("PidSpeed"), add(absf("PidLastSpeed"), "DriveSlewPctPerLoop")), [
            setvar("PidSpeed", mul(add(absf("PidLastSpeed"), "DriveSlewPctPerLoop"),
                                   div("PidSpeed", absf("PidSpeed")))),
        ]),
        setvar("PidLastSpeed", "PidSpeed"),
        # heading hold
        setvar("HeadingError", sub("TargetRotation", gyro_rot())),
        setvar("HeadingCorrection", mul("HeadingKp", "HeadingError")),
        *clamp_stmts("HeadingCorrection", "HeadingMaxCorrectionPct"),
        set_motor_vel("LeftDrive", add("PidSpeed", "HeadingCorrection")),
        set_motor_vel("RightDrive", sub("PidSpeed", "HeadingCorrection")),
        spin("LeftDrive"),
        spin("RightDrive"),
        *settle_stmts("DriveToleranceIn"),
        wait("PidLoopSec"),
    ]
    return [
        set_motor_pos("LeftDrive", 0),
        set_motor_pos("RightDrive", 0),
        setvar("PidStartTime", timer()),
        setvar("PidPrevError", "PidTargetIn"),
        setvar("PidIntegral", 0),
        setvar("PidLastSpeed", 0),
        setvar("PidSettledSec", 0),
        setvar("PidDone", 0),
        repeat_until(cmp(">", "PidDone", 0), loop),
        stop_motor("LeftDrive"),
        stop_motor("RightDrive"),
    ]


def pid_turn_body():
    loop = [
        setvar("PidError", sub("TargetRotation", gyro_rot())),
        *integral_stmts("TurnIntegralZoneDeg"),
        setvar("PidDerivative", div(sub("PidError", "PidPrevError"), "PidLoopSec")),
        setvar("PidPrevError", "PidError"),
        setvar("PidSpeed", add(add(mul("TurnKp", "PidError"), mul("TurnKi", "PidIntegral")),
                               mul("TurnKd", "PidDerivative"))),
        *clamp_stmts("PidSpeed", "TurnMaxSpeedPct"),
        *min_speed_stmts("TurnToleranceDeg", "TurnMinSpeedPct"),
        set_motor_vel("LeftDrive", "PidSpeed"),
        set_motor_vel("RightDrive", sub(0, "PidSpeed")),
        spin("LeftDrive"),
        spin("RightDrive"),
        *settle_stmts("TurnToleranceDeg"),
        wait("PidLoopSec"),
    ]
    return [
        setvar("PidTimeoutSec", "TurnTimeoutSec"),
        setvar("PidStartTime", timer()),
        setvar("PidPrevError", sub("TargetRotation", gyro_rot())),
        setvar("PidIntegral", 0),
        setvar("PidSettledSec", 0),
        setvar("PidDone", 0),
        repeat_until(cmp(">", "PidDone", 0), loop),
        stop_motor("LeftDrive"),
        stop_motor("RightDrive"),
    ]


def drive(dist_expr, timeout_var="DriveTimeoutSec"):
    return [setvar("PidTargetIn", dist_expr), setvar("PidTimeoutSec", timeout_var),
            call("pidDrive", "proto_pid_drive")]


def turn_by(delta_expr):
    return [setvar("TargetRotation", add("TargetRotation", delta_expr)),
            call("pidTurn", "proto_pid_turn")]


def pick_body():
    return [
        set_stopping("Claw", "coast"),
        spin_for("Claw", "fwd", "ClawAboveGroundDeg"),
        *drive("MoveBeforePickIn", "MoveBeforePickTimeoutSec"),
        wait("WaitBeforeClampSec"),
        cylinder("extend"),
        set_motor_vel("Claw", 100),
        wait("WaitClampSettleSec"),
        spin_for("Claw", "rev", "ClawMotorMoveDeg"),
        cylinder("retract"),
        *drive(sub(0, "MoveBeforePickIn"), "MoveBeforePickTimeoutSec"),
        wait("WaitDropSettleSec"),
        set_motor_vel("Claw", 50),
        spin_for("Claw", "fwd", sub("ClawMotorMoveDeg", "ClawAboveGroundDeg")),
        set_stopping("Claw", "hold"),
    ]


def fire_body():
    return [
        spin("Cata", "fwd"),
        wait("CataThrowTimeSec"),
        spin("Cata", "rev"),
        wait("CataWindTime"),
        stop_motor("Cata"),
    ]


def main_body():
    params = [setvar(name, default) for _, name, default in VARIABLES if default is not None]
    return params + [
        setvar("DriveInPerMotorDeg",
               div(mul(mul("WheelTravelMM", "DriveGearRatio"), "DriveCalibration"), mul(25.4, 360))),
        stmt("iq_sensing_inertial_calibrate"),
        stmt("iq_sensing_set_gyro_rotation", field("GYRO", "BrainInertial") + value("VALUE", 0)),
        setvar("TargetRotation", 0),
        set_stopping("LeftDrive", "brake"),
        set_stopping("RightDrive", "brake"),
        set_torque("LeftDrive", 100),
        set_torque("RightDrive", 100),
        set_torque("Cata", 100),
        set_motor_vel("Cata", 100),
        set_stopping("Cata", "hold"),
        set_torque("Claw", 100),
        set_motor_vel("Claw", 100),
        set_stopping("Claw", "hold"),
        compressor("on"),
        cylinder("retract"),
        spin_for("Claw", "rev", "ClawAboveGroundDeg"),
        spin("Cata", "rev"),
        wait("CataWindTime"),
        stop_motor("Cata"),
        stmt("iq_sensing_reset_timer"),
        repeat_until(cmp(">=", timer(), "AutonDurationSec"), [
            call("pickAndLoadBag", "proto_pick_and_load"),
            *drive(sub(0, "DriveDistIn")),
            *turn_by(sub(0, "TurnAngleDeg")),
            call("fireAndReloadCatapult", "proto_fire_and_reload"),
            *turn_by("TurnAngleDeg"),
            *drive("DriveDistIn"),
            wait("WaitAtLoadingZoneSec"),
        ]),
        stop_motor("LeftDrive"),
        stop_motor("RightDrive"),
        stop_motor("Cata"),
        stop_motor("Claw"),
        compressor("off"),
    ]


def build_workspace():
    vars_xml = "".join('<variable id="%s">%s</variable>' % (vid, name) for vid, name, _ in VARIABLES)
    blocks = [
        hat_when_started(-1400, -2400, main_body()),
        procedure("def_pick_and_load", "proto_pick_and_load", "pickAndLoadBag", -300, -2400, pick_body()),
        procedure("def_fire_and_reload", "proto_fire_and_reload", "fireAndReloadCatapult", -300, -1500, fire_body()),
        procedure("def_pid_drive", "proto_pid_drive", "pidDrive", 600, -2400, pid_drive_body()),
        procedure("def_pid_turn", "proto_pid_turn", "pidTurn", 1700, -2400, pid_turn_body()),
    ]
    xml_text = '<xml xmlns="https://developers.google.com/blockly/xml"><variables>%s</variables>%s</xml>' % (
        vars_xml, "".join(blocks))
    xml.dom.minidom.parseString(xml_text)  # validate well-formedness
    return xml_text


def motor_cfg(name, port, reversed_):
    return {"port": [port], "name": name, "customName": True, "deviceType": "Motor", "deviceClass": "motor",
            "setting": {"reversed": "true" if reversed_ else "false", "fwd": "forward", "rev": "reverse"},
            "triportSourcePort": 22}


def main():
    base = json.load(open(os.path.join(SRC, "Auton-478F.iqblocks"), encoding="utf-8"))
    cfg = [d for d in base["robotConfig"] if d["deviceType"] != "Drivetrain"]
    cfg.insert(2, motor_cfg("LeftDrive", 1, False))
    cfg.insert(3, motor_cfg("RightDrive", 2, True))

    project = dict(base)
    project["workspace"] = build_workspace()
    project["robotConfig"] = cfg
    project["slot"] = 5
    with open(os.path.join(SRC, "Auton-478F-PID.iqblocks"), "w", encoding="utf-8", newline="") as f:
        json.dump(project, f, separators=(",", ":"))

    code = open(os.path.join(SRC, "Auton-478F-PID.py"), encoding="utf-8").read()
    py_project = {
        "mode": "Text",
        "hardwareTarget": "brain",
        "textContent": code,
        "textLanguage": "python",
        "robotConfig": [],
        "slot": 6,
        "platform": "IQ",
        "sdkVersion": base.get("sdkVersion"),
        "appVersion": base.get("appVersion"),
        "fileFormat": "2.0.0",
        "targetBrainGen": "Second",
        "v5SoundsEnabled": False,
    }
    with open(os.path.join(SRC, "Auton-478F-PID.iqpython"), "w", encoding="utf-8", newline="") as f:
        json.dump(py_project, f, separators=(",", ":"))
    print("wrote Auton-478F-PID.iqblocks and Auton-478F-PID.iqpython")


if __name__ == "__main__":
    main()
