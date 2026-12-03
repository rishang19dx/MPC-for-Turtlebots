"""Build the AR-521 end-sem presentation (presentation/nmpc_presentation.pptx).

Design system mirrors the MTP end-term deck: 720x405 pt, navy title/closing slides,
Lora headings, Lato body, orange-red accent, section kicker + page number, captions
and citation footers, speaker notes with [m:ss] timings.

Run from the project root:  python3 presentation/make_deck.py
"""
import os
from PIL import Image
from pptx import Presentation
from pptx.util import Pt, Emu
from pptx.dml.color import RGBColor
from pptx.enum.shapes import MSO_SHAPE
from pptx.enum.text import PP_ALIGN, MSO_ANCHOR, MSO_AUTO_SIZE

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
A = os.path.join(ROOT, "presentation", "assets")
MEDIA = os.path.join(ROOT, "media")
FIG = os.path.join(ROOT, "results", "figures")
OUT = os.path.join(ROOT, "presentation", "nmpc_presentation.pptx")

NAVY, BODY, MUTED, ACC = "1b2130", "5e6778", "8a93a3", "d15539"
LIGHT, BLUE, SALMON, PALE, WHITE = "f1f4f6", "2a78d6", "f1a48f", "c9d0db", "ffffff"
HEAD, TEXT, MONO = "Lora", "Lato", "JetBrains Mono"


def rgb(h):
    return RGBColor.from_string(h)


prs = Presentation()
prs.slide_width, prs.slide_height = Emu(9144000), Emu(5143500)
BLANK = prs.slide_layouts[6]


# ---------------------------------------------------------------- primitives
def textbox(s, x, y, w, h, paras, size=11, color=BODY, font=TEXT, bold=False, align="l",
            anchor="t", italic=False, spacing=1.15, space_after=0):
    """paras: str | list of paragraphs; a paragraph is str or list of runs (text, {overrides})."""
    tb = s.shapes.add_textbox(Pt(x), Pt(y), Pt(w), Pt(h))
    tf = tb.text_frame
    tf.word_wrap = True
    tf.auto_size = MSO_AUTO_SIZE.NONE
    tf.margin_left = tf.margin_right = tf.margin_top = tf.margin_bottom = 0
    tf.vertical_anchor = {"t": MSO_ANCHOR.TOP, "m": MSO_ANCHOR.MIDDLE, "b": MSO_ANCHOR.BOTTOM}[anchor]
    if isinstance(paras, str):
        paras = [paras]
    for i, para in enumerate(paras):
        p = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
        p.alignment = {"l": PP_ALIGN.LEFT, "c": PP_ALIGN.CENTER, "r": PP_ALIGN.RIGHT}[align]
        p.line_spacing = spacing
        p.space_after = Pt(space_after)
        runs = [(para, {})] if isinstance(para, str) else para
        for text, o in runs:
            r = p.add_run()
            r.text = text
            f = r.font
            f.name = o.get("font", font)
            f.size = Pt(o.get("size", size))
            f.bold = o.get("bold", bold)
            f.italic = o.get("italic", italic)
            f.color.rgb = rgb(o.get("color", color))
    return tb


def rect(s, x, y, w, h, fill, line=None, radius=None, weight=1.0, shape=None):
    shp = s.shapes.add_shape(shape or (MSO_SHAPE.ROUNDED_RECTANGLE if radius else MSO_SHAPE.RECTANGLE),
                             Pt(x), Pt(y), Pt(w), Pt(h))
    if radius:
        shp.adjustments[0] = radius
    if fill:
        shp.fill.solid()
        shp.fill.fore_color.rgb = rgb(fill)
    else:
        shp.fill.background()
    if line:
        shp.line.color.rgb = rgb(line)
        shp.line.width = Pt(weight)
    else:
        shp.line.fill.background()
    shp.shadow.inherit = False
    return shp


def badge(s, x, y, n, fill=NAVY, d=26):
    c = rect(s, x, y, d, d, fill, shape=MSO_SHAPE.OVAL)
    tf = c.text_frame
    tf.margin_left = tf.margin_right = tf.margin_top = tf.margin_bottom = 0
    tf.vertical_anchor = MSO_ANCHOR.MIDDLE
    p = tf.paragraphs[0]
    p.alignment = PP_ALIGN.CENTER
    r = p.add_run()
    r.text = str(n)
    r.font.name, r.font.size, r.font.bold, r.font.color.rgb = TEXT, Pt(11.5), True, rgb(WHITE)
    return c


def picture(s, path, x, y, w=None, h=None, box=None):
    """Place an image by width, by height, or fitted and centred inside box=(w, h)."""
    iw, ih = Image.open(path).size
    ar = iw / ih
    if box:
        bw, bh = box
        if bw / bh > ar:
            h, w = bh, bh * ar
            x += (bw - w) / 2
        else:
            w, h = bw, bw / ar
            y += (bh - h) / 2
    elif w and not h:
        h = w / ar
    elif h and not w:
        w = h * ar
    s.shapes.add_picture(path, Pt(x), Pt(y), Pt(w), Pt(h))
    return x, y, w, h


def notes(s, text):
    s.notes_slide.notes_text_frame.text = text


PAGE = [0]


def content_slide(kicker, title, subtitle=None, cites=None):
    s = prs.slides.add_slide(BLANK)
    PAGE[0] += 1
    s.background.fill.solid()
    s.background.fill.fore_color.rgb = rgb(WHITE)
    textbox(s, 36, 14, 432, 16, kicker, size=9.5, color=NAVY, bold=True)
    textbox(s, 36, 30, 648, 34, title, size=22, color=NAVY, font=HEAD, bold=True, spacing=1.0)
    if subtitle:
        textbox(s, 36, 64, 648, 18, subtitle, size=11, color=BODY)
    textbox(s, 648, 378, 36, 14, str(PAGE[0]), size=9, color=BODY, align="r")
    if cites:
        textbox(s, 36, 366, 590, 30, cites, size=6.5, color=MUTED, spacing=1.0)
    return s


def item(s, x, y, w, n, head, body, fill=NAVY, h=64):
    badge(s, x, y, n, fill)
    textbox(s, x + 34, y + 1, w - 34, h, [[(head, {"bold": True, "color": NAVY, "size": 12})],
                                          [(body, {})]], size=10.5, color=BODY, space_after=2)


def stat(s, x, y, w, big, small, color=BLUE, size=24):
    textbox(s, x, y, w, 30, big, size=size, color=color, font=HEAD, bold=True, spacing=1.0)
    textbox(s, x, y + 31, w, 30, small, size=9.5, color=BODY)


def callout(s, x, y, w, h, runs, size=10):
    rect(s, x, y, w, h, LIGHT, radius=0.08)
    textbox(s, x + 12, y + 8, w - 24, h - 14, runs, size=size, color=NAVY, anchor="m")


def caption(s, x, y, w, text, h=22):
    textbox(s, x, y, w, h, text, size=8, color=BODY, italic=True, spacing=1.05)


def bullets(s, x, y, w, h, items, size=10.5, dot=ACC):
    paras = [[("●  ", {"color": dot, "size": size - 3}), (t, {})] for t in items]
    textbox(s, x, y, w, h, paras, size=size, color=BODY, space_after=6)


# ================================================================ 1 Title
s = prs.slides.add_slide(BLANK)
PAGE[0] += 1
s.background.fill.solid()
s.background.fill.fore_color.rgb = rgb(NAVY)
rect(s, 436, 0, 284, 405, WHITE)
picture(s, os.path.join(MEDIA, "nmpc_horizon.gif"), 444, 46, box=(268, 262))
caption(s, 448, 318, 260, "NMPC-CBF tracking a random spline: blue dots are the predicted horizon, dotted circles the LiDAR obstacles (3× speed).", h=34)
textbox(s, 36, 40, 390, 16, "AR-521  ·  CONTROL FOR ROBOTIC SYSTEMS", size=9.5, color=SALMON, bold=True)
textbox(s, 36, 62, 395, 70, ["NMPC Trajectory Tracking"], size=27, color=WHITE, font=HEAD, bold=True, spacing=1.0)
textbox(s, 36, 100, 395, 44, "with LiDAR obstacle avoidance, from TurtleBot3 simulation to a TurtleBot 4", size=15.5, color=PALE, font=HEAD, spacing=1.05)
textbox(s, 36, 160, 380, 50, "A CasADi + IPOPT controller with control-barrier-function constraints, benchmarked against three classical tracking laws in simulation and Gazebo.", size=11, color=PALE, spacing=1.2)
textbox(s, 36, 252, 180, 14, "PRESENTED BY", size=8, color=SALMON, bold=True)
textbox(s, 36, 266, 190, 24, "Rishang Yadav", size=16, color=WHITE, font=HEAD, bold=True)
textbox(s, 236, 252, 180, 14, "ROLL NUMBER", size=8, color=SALMON, bold=True)
textbox(s, 236, 266, 180, 24, "B23173", size=16, color=WHITE, font=HEAD, bold=True)
textbox(s, 36, 362, 390, 16, "Indian Institute of Technology Mandi  ·  End-semester project  ·  November 2026", size=9, color=PALE)
notes(s, """[0:30]
Good morning. I'm Rishang Yadav, and this is my end-semester project for AR-521, Control for Robotic Systems.

The task: make a differential-drive TurtleBot follow a moving reference trajectory while avoiding obstacles it only sees through its LiDAR. The study is done on a simulated TurtleBot3 Burger, and the same code drives our TurtleBot 4. I built a nonlinear model predictive controller with control-barrier-function obstacle constraints, and compared it fairly against three classical tracking controllers.

[Point at the GIF] This is the controller running. The blue dots are its plan for the next two seconds, and the dotted circles are the obstacles as the LiDAR perceives them.""")

# ================================================================ 2 Problem
s = content_slide("1  ·  Problem", "Track a moving reference, miss what the LiDAR sees",
                  cites="Problem statement, AR-521 end-semester project. Simulation: ROBOTIS TurtleBot3 Burger model. Hardware: TurtleBot 4 (iRobot Create 3 base, RPLIDAR A1, Raspberry Pi 4).")
item(s, 36, 92, 300, 1, "Moving references",
     "Circle, figure-8, Lissajous, random splines and point-to-point, starting from random poses (±0.2 m, ±π/6).")
item(s, 36, 170, 300, 2, "Real actuator limits",
     "Each wheel tops out at 0.22 m/s, so forward speed and turning share one budget: |v| + 0.08|ω| ≤ 0.22 m/s.", fill=ACC)
item(s, 36, 248, 300, 3, "Obstacles sensed online",
     "Static obstacles seen only by a 5 Hz, 360-beam LiDAR, with odometry for feedback. No map, no ground truth.")
picture(s, os.path.join(FIG, "obstacles_xy_random_spline.png"), 372, 82, box=(300, 256))
caption(s, 372, 340, 312, "Random-spline scenario: reference (dashed), true obstacles (grey), footprint-inflated boundary (dotted).")
notes(s, """[0:45]
Three things make this harder than textbook tracking.

First, the reference moves: circles, figure-8s, Lissajous curves, random splines and point-to-point motions, and the robot starts off the reference.

Second, the Burger's limits are coupled. Each wheel can only do 0.22 metres per second, so going fast and turning hard compete for the same budget. I'll show that shape on the next slides.

Third, obstacles aren't known in advance. The only information is the LiDAR scan, five times a second.

[Point at the plot] This is one of the random-spline scenarios: the dashed reference passes right through obstacles, so the controller has to leave it and come back.""")

# ================================================================ 3 Approach
s = content_slide("1  ·  Problem", "Approach")
cols = [(36, os.path.join(A, "diamond.png"), 1, NAVY, "Model",
         "Unicycle kinematics with the Burger's coupled wheel-speed limits; references from differential flatness."),
        (257, os.path.join(A, "horizon_mid.png"), 2, ACC, "NMPC + CBF",
         "Multiple-shooting NMPC in CasADi / IPOPT at 10 Hz. Obstacles enter as discrete-time control-barrier constraints."),
        (478, os.path.join(A, "success_grouped.png"), 3, NAVY, "Fair benchmark",
         "Kanayama, Samson and SMC under identical limits, sampling, feedback and tuning budget. 30 paired seeds per cell, then Gazebo.")]
for x, img, n, fill, head, body in cols:
    rect(s, x, 84, 206, 128, WHITE, line="e1e5ea", radius=0.05)
    picture(s, img, x + 4, 88, box=(198, 120))
    badge(s, x, 226, n, fill, d=30)
    textbox(s, x + 40, 231, 160, 20, head, size=13, color=NAVY, bold=True)
    textbox(s, x, 266, 200, 80, body, size=10.5, color=BODY, spacing=1.2)
for x in (243, 464):
    textbox(s, x, 136, 14, 20, "›", size=20, color=PALE, align="c")
notes(s, """[0:40]
The approach has three parts.

One: model the robot honestly. A unicycle, but with the real coupled wheel limits, which the classical papers usually ignore.

Two: the controller. A nonlinear MPC that re-plans 20 steps ahead every 100 milliseconds, with obstacles written as control-barrier-function constraints inside the plan.

Three: a fair benchmark. The three classical controllers get exactly the same limits, sampling rate, feedback and tuning budget, and every comparison is paired over the same random seeds. Then the same code is replayed in Gazebo.""")

# ================================================================ 4 Modelling
s = content_slide("2  ·  Modelling", "A unicycle with one shared wheel budget",
                  cites="Oriolo, De Luca, Vendittelli, WMR control via dynamic feedback linearization, IEEE TCST 10(6), 2002\nBrockett, Asymptotic stability and feedback stabilization, 1983")
picture(s, os.path.join(A, "eq_unicycle.png"), 36, 86, h=22)
bullets(s, 36, 124, 316, 230, [
    "Pose (x, y, θ) in the odom frame, inputs (v, ω). Nonholonomic, so no smooth static feedback stabilises a rest point (Brockett): track time-varying references instead.",
    "Zero-order hold with Δt = 0.1 s and one RK4 step: at most 2.2 cm of travel per step.",
    "References from differential flatness: θr, vr and ωr follow from the (x, y) path; the speed profile keeps 20 % headroom for feedback.",
    "One saturation block for every controller: rate limits → box → curvature-preserving diamond scaling.",
])
picture(s, os.path.join(A, "diamond.png"), 372, 76, box=(312, 260))
caption(s, 380, 340, 300, "Feasible (v, ω): the wheel diamond (L = 0.16 m), not the box, is the binding limit.")
notes(s, """[1:00]
The model is the standard unicycle: x-dot is v cos theta, y-dot is v sin theta, theta-dot is omega.

Two consequences matter. It's nonholonomic, so by Brockett's condition no smooth static feedback can park it at a point; that's why we track time-varying references. And position is a flat output, so from any smooth path I can compute the reference heading, speed and turn rate in closed form.

[Point at the diamond] This is the part people skip. Each wheel's rim speed is v plus or minus L over 2 times omega, and each is capped at 0.22. So the feasible set is this blue diamond, not the dashed box from the datasheet. At 0.15 metres per second you can only turn at 0.875 radians per second, a third of the advertised 2.84.

Every controller, including the baselines, goes through the same saturation block, so nobody gets an unfair advantage from the limits.""")

# ================================================================ 5 NMPC formulation
s = content_slide("3  ·  Controller", "NMPC with control-barrier obstacle constraints",
                  subtitle="CasADi SX  ·  multiple shooting  ·  IPOPT warm-started from the shifted solution  ·  on failure replay the old plan (≤ 3×), then brake",
                  cites="Zeng, Zhang, Sreenath, Safety-critical MPC with discrete-time control barrier function, ACC 2021\nAndersson et al., CasADi, Math. Prog. Comp. 11, 2019  ·  Wächter, Biegler, IPOPT, Math. Prog. 106, 2006")
rows = [(92, "Cost", "eq_cost.png", 520, None),
        (146, "Dynamics", "eq_dyn.png", None, 15),
        (196, "Obstacles", "eq_cbf.png", None, 16),
        (218, "", "eq_h.png", None, 18)]
for y, lab, img, w, h in rows:
    if lab:
        textbox(s, 36, y + 2, 100, 16, lab, size=10.5, color=ACC if lab == "Obstacles" else NAVY, bold=True)
    picture(s, os.path.join(A, img), 140, y, w=w, h=h)
textbox(s, 36, 172, 100, 16, "Inputs", size=10.5, color=NAVY, bold=True)
textbox(s, 140, 171, 540, 18, "wheel diamond + box limits, and rate limits |Δv| ≤ 0.05 m/s, |Δω| ≤ 0.3 rad/s per step", size=10.5, color=NAVY)
rect(s, 36, 252, 648, 104, LIGHT, radius=0.07)
textbox(s, 50, 260, 300, 14, "Why these choices", size=10, color=ACC, bold=True)
why = [("1 − cos heading cost", "smooth and 2π-periodic, so no angle-wrap jump."),
       ("Look-ahead ℓ = 5 cm", "puts θ into h, so the barrier can steer, not only brake."),
       ("Discrete CBF, γ = 0.2", "the safety margin shrinks by at most (1 − γ) per step, so it acts before contact."),
       ("Exact L1 slack, ρ = 10⁴", "same answer as hard constraints when feasible, but never infeasible.")]
for i, (a, b) in enumerate(why):
    x = 50 + (i % 2) * 318
    y = 280 + (i // 2) * 34
    textbox(s, x, y, 306, 32, [[(a + ": ", {"bold": True, "color": NAVY}), (b, {})]], size=9.5, color=BODY)
notes(s, """[1:15]
Here's the controller. At every 100-millisecond step it solves this problem over N = 20 steps, so a two-second horizon.

The cost tracks the reference position and heading, penalises deviation from the feed-forward input, and penalises input changes for smoothness. The heading term uses 1 minus cosine, so there's no discontinuity when the angle wraps around.

The dynamics are the RK4 model as multiple-shooting constraints, and the inputs obey the wheel diamond and rate limits from before.

[Point at the obstacle line] The obstacles are the key part. Each obstacle j has a barrier h_j: squared distance from a point 5 cm ahead of the robot to the obstacle centre, minus the inflated radius squared. The discrete-time CBF constraint says h can shrink by at most a factor (1 minus gamma) per step. So the controller starts reacting before contact, unlike a plain distance constraint that only activates when the plan touches the obstacle.

Two details make it work in practice. The 5 cm look-ahead puts heading into h, so the barrier can make the robot steer, not just brake. And the slack with a large L1 penalty gives the same answer as a hard constraint whenever that's feasible, but never makes the solver fail when a new obstacle suddenly appears.""")

# ================================================================ 6 Baselines
s = content_slide("3  ·  Controller", "Three classical baselines, held to the same rules",
                  cites="Kanayama et al., A stable tracking control method for an autonomous mobile robot, ICRA 1990  ·  Samson, Control of chained systems, IEEE TAC 1995\nElyoussef et al., Sliding mode control for kinematic tracking of a wheeled mobile robot, 2014")
data = [["Controller", "Control law (idea)", "Guarantee", "Obstacles"],
        ["Kanayama", "v = vr cos eθ + kx ex,  ω = ωr + vr (ky ey + kθ sin eθ)", "Lyapunov, needs vr > 0", "CBF-QP filter"],
        ["Samson ≡ backstepping", "ω = ωr + k2 vr sinc(eθ) ey + k3 eθ", "V̇ = −k1k2 ex² − k3 eθ²", "CBF-QP filter"],
        ["Kinematic SMC", "surfaces on ex and ey + sin(eθ/2), saturated reaching law", "robust to matched disturbances", "CBF-QP filter"],
        ["NMPC (this work)", "optimise a 20-step plan every 100 ms", "empirical (terminal cost only)", "CBF inside the plan"]]
tbl = s.shapes.add_table(5, 4, Pt(36), Pt(84), Pt(648), Pt(170)).table
widths = [118, 270, 150, 110]
for j, w in enumerate(widths):
    tbl.columns[j].width = Pt(w)
for i, row in enumerate(data):
    tbl.rows[i].height = Pt(30 if i else 26)
    for j, val in enumerate(row):
        c = tbl.cell(i, j)
        c.fill.solid()
        c.fill.fore_color.rgb = rgb(NAVY if i == 0 else ("eaf2fc" if i == 4 else (WHITE if i % 2 else LIGHT)))
        c.margin_left = c.margin_right = Pt(8)
        c.margin_top = c.margin_bottom = Pt(3)
        c.vertical_anchor = MSO_ANCHOR.MIDDLE
        tf = c.text_frame
        tf.word_wrap = True
        p = tf.paragraphs[0]
        r = p.add_run()
        r.text = val
        r.font.size = Pt(9.5 if i else 9)
        r.font.name = MONO if (j == 1 and 0 < i < 4) else TEXT
        r.font.bold = (i == 0) or (j == 0)
        r.font.color.rgb = rgb(WHITE if i == 0 else (BLUE if i == 4 and j in (0, 3) else NAVY))
callout(s, 36, 270, 648, 82, [[("Fairness rules  ", {"bold": True, "color": ACC}),
                                ("Same saturation block, same 10 Hz sampling, same odometry feedback, the same barrier h(x) for obstacles, and the same 24-point gain-tuning budget on held-out seeds, then frozen. Without obstacles the baselines run unfiltered.", {})]], size=10.5)
notes(s, """[0:50]
The baselines are the three classical nonlinear tracking laws.

Kanayama's controller, which is Lyapunov-stable as long as the reference keeps moving. Samson's law; at the kinematic level, backstepping reduces to the same law, so I count it once. And a kinematic sliding-mode controller, which is designed to be robust to matched disturbances.

None of them knows about obstacles, so in obstacle runs each one is wrapped in a CBF-QP safety filter that uses exactly the same barrier function as the NMPC. The filter finds the closest safe command to what the controller wants.

[Point at the callout] The fairness rules matter for the conclusions. Same limits, same sampling, same feedback, same barrier, and every controller got the same tuning budget of 24 grid points on held-out seeds before the gains were frozen.""")

# ================================================================ 7 Architecture
s = content_slide("4  ·  System", "One ROS 2 stack: Gazebo and the TurtleBot 4")
picture(s, os.path.join(A, "arch_tb4.png"), 36, 70, w=648)
textbox(s, 36, 352, 610, 24, "Only the robot-side box changes between Gazebo (TurtleBot3 Burger model) and the TurtleBot 4. On the robot, only the relay is ours; its drivers start at boot.", size=9, color=BODY, spacing=1.1)
notes(s, """[0:50]
This is the software. Everything above the line runs on the laptop, everything below on the TurtleBot 4, or in Gazebo for the simulation study.

The TurtleBot 4's LiDAR scan goes to the obstacle extractor, which segments it, fits circles, transforms them into the odom frame at the scan's timestamp, and inflates them by the robot's 17-centimetre radius. RViz shows the reference, the predicted horizon, the path and the obstacles live.

The tracking controller runs at 10 Hz. It predicts the robot's state forward to compensate for delay, runs whichever controller is selected, applies the shared saturation, and checks watchdogs.

[Point at the relay] The relay is the only node of ours on the robot. If Wi-Fi drops, it stops the robot when commands are older than 0.3 seconds, and it forwards our commands to the base. [Point at the discovery server] The TurtleBot 4 uses a Fast DDS discovery server, so the laptop registers with it to see the robot's topics.

The same core Python package, with 39 unit and closed-loop tests, runs in the fast simulator, in Gazebo and on the robot.""")

# ================================================================ 7b Real-time control
s = content_slide("4  ·  System", "Real-time control: one 100 ms cycle",
                  cites="Rates measured on robot1: /robot1/odom 20.0 Hz, /robot1/scan 7.7 Hz. Solve times: warm-started IPOPT, NMPC-CBF N = 20, 6,254 serial solves (results/tables/solve_time.md).")
picture(s, os.path.join(A, "realtime.png"), 36, 74, w=648)
notes(s, """[0:55]
How the robot is actually controlled in real time.

A timer on the laptop fires every 100 milliseconds. [Point at step 1] It takes whatever odometry and obstacle list arrived last; it never waits for a message. Odometry comes at 20 Hz from the Create 3 base, the LiDAR at 7.7 Hz.

[Step 2] Commands take time to reach the wheels, so the controller predicts where the robot will be when this command lands, by integrating the model through the commands it has already sent. The delay comes from a step test on the robot.

[Step 3] Then the NMPC plans the next two seconds with the obstacle constraints, warm-started from the previous plan, so it usually needs only a few iterations. [Steps 4 to 6] Only the first input is used: it is saturated with the same limits as every other controller, sent over Wi-Fi, and the relay on the robot passes it to the base.

[Point at the bar] The solve takes 10 milliseconds at the median and 21 at the 99th percentile, so most of the 100-millisecond period is headroom. The solver is capped at 80 milliseconds so it can never overrun.

[Point at the bottom row] And five things stop the robot if anything goes wrong: solver fallback, stale-data watchdogs, a proximity stop, the relay's Wi-Fi timeout, and the operator's e-stop.""")

# ================================================================ 8 Protocol
s = content_slide("5  ·  Experiments", "Protocol: three tiers, paired seeds")
tiers = [(36, "icon_chart.png", "Kinematic simulator", "Statistical bulk: 30 paired seeds per cell. Suites for tracking, robustness (delay, noise, wheel mismatch, offsets), obstacles, horizon, γ and timing."),
         (257, "logo_gazebo.png", "Gazebo", "Same seeds through the full ROS 2 pipeline: encoder odometry for feedback, LiDAR obstacle extraction, p3d ground truth for scoring only."),
         (478, "icon_bot.png", "TurtleBot 4", "Same laptop nodes over Wi-Fi, relay on the robot; its own limits (0.31 m/s), Burger reference speeds. Hardware evaluation is in progress.")]
for x, icon, head, body in tiers:
    rect(s, x, 84, 206, 166, WHITE, line="e1e5ea", radius=0.06)
    picture(s, os.path.join(A, icon), x + 14, 98, w=34)
    textbox(s, x + 58, 106, 140, 20, head, size=12.5, color=NAVY, bold=True)
    textbox(s, x + 14, 142, 180, 104, body, size=10, color=BODY, spacing=1.2)
callout(s, 36, 264, 648, 88, [[("Paired design  ", {"bold": True, "color": ACC}),
                                ("seed s fixes the reference, initial offset, noise sequence and obstacles, so every controller sees the same seed.  ", {}),
                                ("Metrics  ", {"bold": True, "color": ACC}),
                                ("RMSE and max error over t ∈ [5 s, T], heading error, effort, saturation, min clearance, collisions, success, solve time.  ", {}),
                                ("Statistics  ", {"bold": True, "color": ACC}),
                                ("median [IQR], 95 % bootstrap CI, paired Wilcoxon signed-rank with Holm correction.", {})]], size=10)
notes(s, """[0:40]
Evaluation runs in three tiers.

The kinematic simulator provides the statistics: 30 paired seeds per cell, across tracking, robustness sweeps, obstacles, and ablations.

Gazebo replays the same seeds through the real software stack, with wheel-encoder odometry as feedback and the LiDAR pipeline in the loop; Gazebo's perfect pose is used only for scoring.

The hardware tier is a TurtleBot 4, driven by the same laptop nodes; those are demonstration laps measured against odometry only, so I treat them as a demonstration and not as an accuracy result.

The design is paired: one seed fixes everything random, so differences between controllers are differences between controllers. I use paired Wilcoxon tests with Holm correction.""")

# ================================================================ 9 Obstacles (hook)
s = content_slide("6  ·  Results", "With obstacles, only the NMPC reaches the goal",
                  cites="60 LiDAR-perceived scenarios (30 point-to-point + 30 random-spline seeds), 2 obstacles each, kinematic simulator. results/tables/obstacles_summary.md")
picture(s, os.path.join(MEDIA, "obstacle_compare.gif"), 36, 80, box=(262, 262))
caption(s, 36, 344, 270, "Same scenario, same LiDAR, same limits (3× speed). One illustrative run.")
stat(s, 318, 80, 175, "100 %", "goal reached by every NMPC variant, with 0 collisions")
stat(s, 503, 80, 181, "0–60 %", "baselines + CBF-QP: never collide, but stall in front of obstacles", color=ACC)
picture(s, os.path.join(A, "success_grouped.png"), 318, 150, box=(366, 183))
textbox(s, 318, 336, 366, 24, "The CBF-QP filter is myopic: it only removes the unsafe part of a command that still points at the reference behind the obstacle. The NMPC commits to a side seconds earlier.", size=8.5, color=NAVY, spacing=1.1)
notes(s, """[1:15]
This is the headline result.

[Point at the GIF] Same scenario, same LiDAR, same limits. Top left is the NMPC: it swings around both obstacles and finishes. The three baselines, each behind a CBF-QP safety filter, stall in front of the first obstacle. By the end only the NMPC is on the goal: Samson creeps round late, and the other two are still metres off. Safe, but stuck.

Across 60 LiDAR-perceived scenarios, every NMPC variant, with CBF, distance or potential-field constraints, reaches the goal 100 per cent of the time with zero collisions.

The baselines also never collide; the filter does its job. But they reach the goal in 0 to 3 per cent of point-to-point runs and 37 to 60 per cent of random-spline runs.

Why: the filter is myopic. It only removes the unsafe component of a command that still points at the reference behind the obstacle, so the robot freezes. The NMPC sees the obstacle in its two-second plan and commits to going around it early. So the advantage comes from prediction and constraints, not from better tracking.""")

# ================================================================ 10 Tracking
s = content_slide("6  ·  Results", "Without obstacles: NMPC wins where preview matters",
                  cites="30 paired seeds per family, nominal kinematic setting; paired Wilcoxon signed-rank, Holm-corrected. results/tables/tracking_summary.md, tracking_wilcoxon.md")
picture(s, os.path.join(FIG, "tracking_rmse_box.png"), 36, 80, w=648)
caption(s, 36, 247, 648, "Position RMSE per reference family over 30 paired seeds (log scale).", h=14)
rect(s, 36, 266, 318, 88, "eaf2fc", radius=0.08)
textbox(s, 48, 274, 296, 74, [[("NMPC significantly best", {"bold": True, "color": BLUE})],
                              [("Lissajous, random splines and point-to-point: varying curvature and stops, where the horizon previews what's coming.", {})]],
        size=10, color=NAVY, space_after=3)
rect(s, 366, 266, 318, 88, LIGHT, radius=0.08)
textbox(s, 378, 274, 296, 74, [[("Static laws hold their own", {"bold": True, "color": NAVY})],
                               [("Kanayama wins the circle; SMC the figure-8 and sinusoid. All differences are tenths of a millimetre.", {})]],
        size=10, color=NAVY, space_after=3)
notes(s, """[0:50]
Without obstacles, every controller is accurate to well under a millimetre in the nominal simulator, so these differences are tenths of a millimetre. Honest framing matters here.

NMPC is significantly the best, after Holm correction, on the references where curvature varies or the robot has to stop: Lissajous, random splines and point-to-point. That's exactly where previewing the next two seconds helps.

On constant or slowly-varying curvature, a well-tuned static law is just as good or better: Kanayama on the circle, SMC on the figure-8 and the sinusoid. So NMPC does not dominate everywhere.""")

# ================================================================ 11 Robustness
s = content_slide("6  ·  Results", "Delay hurts everyone; model mismatch hurts NMPC",
                  cites="Robustness sweeps: input delay, pose noise, wheel-radius asymmetry, initial offset; 30 paired seeds per point. results/tables/robustness_summary.md")
picture(s, os.path.join(MEDIA, "delay_compare.gif"), 36, 80, box=(250, 250))
caption(s, 36, 334, 260, "300 ms input delay: NMPC with and without delay compensation vs baselines (3× speed).")
stat(s, 306, 80, 180, "0.2 mm", "NMPC RMSE with delay compensation, up to 400 ms")
stat(s, 496, 80, 188, "~1000×", "degradation for every controller without it", color=ACC)
picture(s, os.path.join(FIG, "robustness_degradation.png"), 306, 148, w=378)
bullets(s, 306, 254, 378, 100, [
    "Pose noise and asymmetric wheel radii: NMPC degrades faster than the static laws; SMC is the most robust to wheel asymmetry.",
    "Large initial offsets: NMPC is the most robust, since constraints and preview avoid saturation-induced overshoot.",
], size=10)
notes(s, """[1:00]
Robustness tells a more mixed story.

Input delay is the dominant failure mode for every controller. [Point at the GIF] With 300 milliseconds of delay the classical laws oscillate. Because the NMPC has a model, compensating is natural: it predicts where the robot will be when the command actually lands, through the commands it already sent. With that, its error stays at about 0.2 millimetres up to 400 milliseconds, while everything else degrades by around a thousand times.

But the model is also the weakness. Under pose noise and asymmetric wheel radii, which is model mismatch the NMPC can't see, it degrades faster than the static laws, and sliding mode is clearly the most robust. A disturbance observer or online wheel calibration would be the fix.

With large initial offsets, NMPC is the most robust: the constraints and preview avoid the overshoot that saturation causes in the static laws.""")

# ================================================================ 12 Compute + ablations
s = content_slide("6  ·  Results", "Fast enough, with room to spare",
                  cites="Warm-started IPOPT, serial runs on a laptop CPU, 6254 solves per configuration. results/tables/solve_time.md, ablation_horizon.md, ablation_gamma.md")
picture(s, os.path.join(FIG, "solve_time_cdf.png"), 36, 78, box=(300, 196))
for i, (big, small) in enumerate([("10.1 ms", "median solve,\nN = 20 with obstacles"), ("20.8 ms", "p99 solve time"), ("0", "missed 100 ms\ndeadlines")]):
    stat(s, 36 + i * 102, 282, 100, big, small, color=BLUE if i != 2 else ACC, size=20)
picture(s, os.path.join(FIG, "ablation_horizon.png"), 356, 76, box=(328, 136))
picture(s, os.path.join(FIG, "ablation_gamma.png"), 356, 214, box=(328, 136))
textbox(s, 356, 350, 328, 14, "Horizon beyond N ≈ 10 buys little accuracy; smaller γ keeps a larger margin.", size=8, color=BODY, italic=True)
notes(s, """[0:45]
Is it fast enough? Yes, comfortably.

With 20 steps and obstacle constraints, the warm-started solver takes about 10 milliseconds at the median and 21 at the 99th percentile, against a 100-millisecond control period. Zero missed deadlines in over six thousand solves.

[Point at the ablations] Two ablations. Increasing the horizon beyond about 10 steps buys little tracking accuracy but costs solve time. And the CBF parameter gamma behaves as theory predicts: smaller gamma keeps a larger safety margin, and at gamma equal to 1 the CBF reduces to the plain distance constraint.""")

# ================================================================ 13 Gazebo GIFs
s = content_slide("7  ·  Gazebo", "Gazebo: NMPC goes around, SMC + filter stalls",
                  cites="Gazebo Classic 11, full ROS 2 pipeline (encoder odometry, LiDAR extraction, 10 Hz loop). results/tables/gazebo_summary.md, gazebo_rank_agreement.md")
picture(s, os.path.join(MEDIA, "gazebo_nmpc_figure8.gif"), 36, 80, w=318)
picture(s, os.path.join(MEDIA, "gazebo_smc_cbfqp_figure8.gif"), 366, 80, w=318)
textbox(s, 36, 262, 318, 30, [[("NMPC-CBF  ", {"bold": True, "color": BLUE}), ("completes the figure-8 around both obstacles (one run, 2× speed).", {})]], size=9.5, color=BODY)
textbox(s, 366, 262, 318, 30, [[("SMC + CBF-QP  ", {"bold": True, "color": "b37a00"}), ("stalls, cuts across, then stops at the second obstacle (one run, 2× speed).", {})]], size=9.5, color=BODY)
callout(s, 36, 296, 648, 58, [[("Tracking on the same seeds (figure-8 ×10, random spline ×6)  ", {"bold": True, "color": ACC}),
                                ("all four controllers succeed in both simulators, but true-pose RMSE rises from 0.1–0.6 mm to 3.2–5.8 mm and the ranking reshuffles (SMC drops to last). Odometry drift swamps sub-millimetre differences.", {})]], size=9.5)
notes(s, """[0:50]
Does it survive a real software stack? These are Gazebo runs with the complete ROS 2 pipeline: wheel-encoder odometry for feedback, not Gazebo's perfect pose, and the LiDAR extractor in the loop.

[Point left] NMPC with CBF completes the figure-8 around both obstacles. [Point right] SMC behind the safety filter stalls at the first obstacle, cuts across, and stops at the second. The same qualitative behaviour as in the kinematic simulator, here from a single Gazebo run per controller.

For obstacle-free tracking on the same seeds, all controllers succeed, but the true error grows from tenths of a millimetre to a few millimetres, and the ranking reshuffles: SMC goes from best to worst. The lesson is that sub-millimetre rankings don't transfer, because odometry drift dominates. The next slide shows the obstacle result over ten seeds.""")

# ================================================================ 13b Gazebo obstacle statistics
s = content_slide("7  ·  Gazebo", "Gazebo, 10 seeds: the obstacle result holds",
                  cites="Same random-spline seeds 0–9, two LiDAR-perceived cylinders, full ROS 2 pipeline, 4 Gazebo instances in parallel. results/tables/gazebo_summary.md")
picture(s, os.path.join(A, "gazebo_obstacles.png"), 36, 80, box=(380, 204))
caption(s, 36, 288, 380, "Goal reached out of 10, same seeds: light = kinematic simulator, dark = Gazebo.")
stat(s, 436, 84, 248, "9 / 10", "NMPC-CBF reached the goal in Gazebo, with 0 collisions")
stat(s, 436, 152, 248, "5–7 / 10", "baselines + CBF-QP, also 0 collisions; within one run of the kinematic study", color=ACC)
textbox(s, 436, 222, 248, 60, "LiDAR extraction vs ground truth: 97.5 % of obstacles detected, 1.7 cm median centre error, 0.065 false positives per scan.", size=9.5, color=BODY, spacing=1.15)
callout(s, 36, 306, 648, 48, [[("The one NMPC failure was real-time, not planning  ", {"bold": True, "color": ACC}),
                               ("with four Gazebo instances on the CPU, solves near an obstacle hit the 80 ms cap three times in a row; the fallback braked and the solver never restarted.", {})]], size=9.5)
notes(s, """[0:45]
The previous slide was one run. This is ten seeds, the same seeds as the kinematic study, through the full ROS 2 stack.

NMPC reached the goal in nine of ten, the filtered baselines in five to seven, and nobody collided. The baselines' numbers match the kinematic simulator to within one run on the same seeds, so the obstacle result is not a simulator artefact.

The one NMPC failure is worth explaining because it is not a planning failure. Four Gazebo instances shared the CPU, so solve times rose to about 25 milliseconds median. Near an obstacle three solves in a row hit the 80-millisecond cap; the fallback braked, and the cold-started solver never got going again. That is a real-time engineering issue, and it is the motivation for the solver study later.""")

# ================================================================ 14 What Gazebo exposed
s = content_slide("7  ·  Gazebo", "What Gazebo caught that the simulator missed",
                  cites="Borges, Aldon, Line extraction in 2D range images, J. Intell. Robot. Syst. 40, 2004  ·  tf2 MessageFilter, ROS 2 Humble")
picture(s, os.path.join(A, "gazebo_vs_kinematic_tracking.png"), 36, 80, box=(330, 206))
caption(s, 36, 290, 330, "Figure-8 tracking, same seeds: Gazebo true-pose RMSE (mm) vs kinematic RMSE. Rankings do not carry over.")
item(s, 388, 92, 296, 1, "One obstacle seen as two",
     "Long segments were split into 0.4 m chunks to model walls; a 0.18 m cylinder's visible arc (≈ 0.55 m) was split too, giving about one false positive per scan. 0.7 m chunks fixed it.", fill=ACC, h=110)
item(s, 388, 222, 296, 2, "Scans from the future",
     "Scans arrived stamped ≈ 25 ms ahead of the newest odometry transform, so the tf lookup at the scan stamp always failed. Fix: queue each scan until its transform arrives.", h=110)
notes(s, """[0:45]
Gazebo also found two real bugs the kinematic simulator could not.

First, perception. To represent walls I split long LiDAR segments into chunks and fitted a circle to each. With 0.4-metre chunks, a single 18-centimetre cylinder, whose visible arc is about 55 centimetres, was also split, so the robot saw two obstacles where there was one, about once per scan. Raising the chunk length to 0.7 metres removed it.

Second, timing. Scans arrived stamped about 25 milliseconds ahead of the newest odometry transform, so looking up the transform at the scan time always failed. The fix was to queue each scan until its transform arrives, which is what tf2's message filter does.""")

# ================================================================ 14b Hardware: TurtleBot 4
s = content_slide("7  ·  Hardware", "TurtleBot 4: first laps on the real robot",
                  cites="robot1, NMPC-CBF figure-8 (a = 0.8 m), cluttered room. Errors relative to the robot's odometry; no ground truth yet. results/tables/hardware_robot1.md")
picture(s, os.path.join(A, "hardware_robot1_paths.png"), 36, 72, box=(648, 170))
stat(s, 36, 252, 200, "4.3 mm", "RMSE of the clean lap (max 15 mm), solve 9.2 ms median, no failures", size=20)
stat(s, 252, 252, 210, "3 of 4", "laps went wrong: a late obstacle detour, weaving, and a solver stuck at its 80 ms cap", color=ACC, size=20)
callout(s, 478, 252, 206, 100, [[("Next  ", {"bold": True, "color": ACC}),
                                 ("tape-measured end pose, synced clocks, repeated laps per controller, and repeating the laps with the stand-still solver restart.", {})]], size=9)
notes(s, """[0:50]
Finally, the real robot. These are our first four laps on the TurtleBot 4, with the same laptop code.

[Point at the right-most lap] The clean lap tracked the reference to about 4 millimetres relative to the robot's odometry, with solve times around 9 milliseconds, the same as in simulation.

The other three went wrong in three different ways, which is useful. [First lap] It tracked well for 54 seconds, then detoured around an obstacle on the last segment. [Second] It weaved around the reference all lap; I don't know why yet, and an obstacle constraint switching on and off or unsynchronised clocks are my candidates. [Third] The solver hit its 80-millisecond cap from the start and the robot braked at 48 seconds and never recovered, exactly the Gazebo seed-6 failure, now on hardware.

These errors are relative to odometry and there are only four laps, so this shows the pipeline works on the robot; it is not yet an accuracy result. Next: tape-measured end poses, synced clocks, and repeated laps with the stand-still solver restart.""")

# ================================================================ E1 Wheel adaptation
s = content_slide("8  ·  Extensions", "Learning the wheels online fixes NMPC's weak spot",
                  cites="Recursive least squares on (s_R, s_L) over a 10-step window, forgetting 0.95 (tuned on held-out seeds 100–107). 30 paired seeds. results/tables/ext_adaptation.md")
picture(s, os.path.join(A, "ext_adaptation.png"), 36, 76, box=(648, 206))
stat(s, 36, 290, 200, "6.59 → 0.19 mm", "RMSE at 5 % wheel asymmetry (SMC: 0.79 mm)", size=20)
stat(s, 260, 290, 190, "unchanged", "nominal tracking (0.147 mm)", color=NAVY, size=20)
stat(s, 474, 290, 210, "+2–3 %", "worse under pose noise, on every seed", color=ACC, size=20)
notes(s, """[0:50]
Four extensions, each aimed at a weakness from the results. First, model mismatch.

The NMPC was the least robust controller to unequal wheel radii. With scale factors on the right and left wheel, the measured change in position and heading over a short window is linear in those two numbers, so a recursive least-squares estimator can learn them online, and the NMPC uses the learned values in its model.

At 5 per cent wheel asymmetry the error falls from 6.6 millimetres to 0.19, now better than sliding mode. Nominal tracking is unchanged. Under pose noise it is slightly worse, 2 to 3 per cent on every seed, because the estimator passes some noise into the model.

One honest caveat: the simulator feeds back the true pose. On the robot, encoder odometry hides the wheel error, and only the gyro heading sees it.""")

# ================================================================ E2 Moving obstacles
s = content_slide("8  ·  Extensions", "Moving obstacles: prediction pays off when fast",
                  cites="Two cylinders crossing a random spline at constant velocity; LiDAR + constant-velocity tracker for every arm (median velocity error 1.6 cm/s). 30 seeds per band. results/tables/ext_dynamic.md")
picture(s, os.path.join(A, "ext_dynamic.png"), 36, 76, box=(648, 206))
stat(s, 36, 290, 210, "97 % vs 43 %", "success at 10–15 cm/s, with vs without obstacle prediction", size=20)
stat(s, 262, 290, 200, "67–87 %", "baselines whose CBF-QP also uses the velocity", color=ACC, size=20)
stat(s, 478, 290, 206, "90 vs 93 %", "at 5–10 cm/s re-planning every 100 ms is enough", color=NAVY, size=20)
notes(s, """[0:50]
Second, moving obstacles. Two cylinders cross the path at constant speed, timed to meet the robot, and keep going, so waiting is always allowed. Every controller sees them through the same LiDAR and the same velocity tracker.

The predictive NMPC moves each obstacle along the horizon at its tracked velocity. At 10 to 15 centimetres per second that is decisive: 97 per cent success, against 43 for the same NMPC treating obstacles as static, which collides in more than half the runs because over two seconds a fast obstacle moves up to 30 centimetres. The baselines, whose filter also gets the velocity, reach 67 to 87.

At slower speeds prediction makes no difference to success; re-planning every 100 milliseconds already keeps up.""")

# ================================================================ E3 Path following
s = content_slide("8  ·  Extensions", "Path following (MPCC): a negative result",
                  cites="Model predictive contouring control (Lam et al. 2010; Liniger et al. 2015), weights tuned with the same 24-point budget. 30 seeds per scenario. results/tables/ext_pathfollow.md")
picture(s, os.path.join(A, "ext_pathfollow.png"), 36, 76, box=(648, 206))
stat(s, 36, 290, 200, "93 / 67 %", "MPCC success with obstacles (tracking NMPC: 100 %)", color=ACC, size=20)
stat(s, 260, 290, 200, "13–43 mm", "MPCC path error away from obstacles", color=ACC, size=20)
stat(s, 484, 290, 200, "0.4 mm", "tracking NMPC away from obstacles: chord-cutting stays inside the detour", size=20)
notes(s, """[0:45]
Third, path following. The tracking reference is a function of time, so after a detour the reference has moved on and the robot cuts a chord. Model predictive contouring control removes the clock: it follows the path's geometry and decides its own progress.

It did not help. With the same tuning budget, the only weights that let it leave the path around obstacles also make it follow the path loosely, so it reached the goal less often and stayed further from the path. And the premise was overstated: away from obstacles the tracking NMPC stays within half a millimetre of the path. I report it as a negative result.""")

# ================================================================ E4 Solvers
s = content_slide("8  ·  Extensions", "Faster solves: compile, don't approximate",
                  cites="Same NMPC-CBF problem (N = 20, two obstacles), 10 random-spline + 10 point-to-point seeds, serial on an idle laptop CPU. results/tables/ext_solvers.md")
picture(s, os.path.join(A, "ext_solvers.png"), 36, 80, box=(360, 220))
caption(s, 36, 304, 360, "Solve-time distributions; red line: the 100 ms control period.")
stat(s, 420, 84, 264, "−13 %", "IPOPT + JIT-compiled C: median 5.4 → 4.7 ms, p99 12.9 → 11.1 ms, identical solutions")
stat(s, 420, 160, 264, "55–60 %", "goal reached by SQP-RTI (one QP per step, qpOASES / OSQP), and it was slower", color=ACC)
textbox(s, 420, 236, 264, 70, "Real-time iteration needs a structure-exploiting QP solver and code generation (acados) to pay off; with generic QP solvers it does not.", size=9.5, color=BODY, spacing=1.15)
notes(s, """[0:40]
Last, computation, motivated by the Gazebo failure. I solved the same problem four ways on an idle machine.

Compiling the problem's functions to C with CasADi's JIT gives exactly the same solutions about 13 per cent faster. The real-time iteration scheme, one QP per step, should be faster in principle, but with the generic QP solvers available here it was slower and far less accurate, reaching the goal in only 55 to 60 per cent of runs. To make it pay off you need a structure-exploiting solver with code generation, like acados.""")


# ================================================================ 15 Limits
s = content_slide("9  ·  Limits and next steps", "Limitations and next steps")
for x, icon, head, color, items_ in [
    (36, "icon_alert.png", "Limitations", ACC, [
        "Pose noise hurts the NMPC more than SMC; wheel errors are fixed by online adaptation, in simulation only.",
        "Time-parameterised tracking cuts a chord inside a detour; MPCC did not do better.",
        "Terminal cost only, no terminal set: stability is checked empirically, and the CBF slacks make safety soft.",
        "Circular obstacles; moving ones tested only in simulation, with a constant-velocity model.",
        "Odometry-only localisation; TurtleBot 4 limits are approximate and hardware evaluation is still to finish."]),
    (372, "icon_rocket.png", "Next steps", BLUE, [
        "Wheel-scale adaptation on the robot, using the IMU heading.",
        "Velocity tracking in the ROS obstacle extractor, so prediction runs in Gazebo and on the robot.",
        "Restart the solver after a fallback brake (the Gazebo seed-6 failure).",
        "TurtleBot 4 runs: step-test dead time, drift vs tape-measured pose, sim vs Gazebo vs robot."])]:
    rect(s, x, 80, 312, 276, WHITE, line="e1e5ea", radius=0.04)
    picture(s, os.path.join(A, icon), x + 16, 94, w=30)
    textbox(s, x + 56, 99, 240, 20, head, size=13, color=NAVY, bold=True)
    bullets(s, x + 16, 140, 284, 210, items_, size=10, dot=color)
notes(s, """[0:50]
Limitations, honestly.

The NMPC depends on its model, so unmodelled wheel asymmetry and noise hurt it more than sliding mode. Because the reference is a function of time, after a detour the robot cuts a chord to catch up instead of retracing the path; you can see that in the horizon animation. I use only a terminal cost, without a terminal set, so stability is verified empirically, not proven, and the slack variables make the CBF guarantee a soft one. Obstacles are static circles, localisation is odometry only, and the hardware evaluation isn't finished.

Next steps follow directly: a disturbance observer or online wheel calibration, a path-following formulation like model predictive contouring control, moving obstacles inside the barrier, and completing the hardware comparison.""")

# ================================================================ 16 Conclusion
s = content_slide("10  ·  Conclusion", "Takeaways")
item(s, 36, 88, 316, 1, "Prediction beats filtering around obstacles",
     "100 % vs 0–60 % success at equal safety (Gazebo: 9/10 vs 5–7/10). The gain comes from the horizon, not from better tracking.", fill=ACC, h=76)
item(s, 36, 178, 316, 2, "Preview helps where references change",
     "Best on varying curvature, stops and known delay; static laws tie on constant curvature and beat it under wheel asymmetry.", h=76)
item(s, 36, 268, 316, 3, "Real time, one tested core",
     "10 ms median, 21 ms p99 inside a 100 ms loop; the same package runs in simulation, in Gazebo and on the robot.", h=76)
tp = s.shapes.add_picture(os.path.join(A, "teaser_poster.jpg"), Pt(372), Pt(92), Pt(312), Pt(175.5))
tp.click_action.hyperlink.address = "https://drive.google.com/file/d/1s82BzaTh3R8ctHW6NBo2Eb_wmIGKKHUl/view"
caption(s, 372, 274, 312, "21-second project teaser: click the image to play it from Drive.", h=14)
notes(s, """[0:40]
To conclude, three takeaways.

One: around obstacles, prediction beats filtering. At equal safety, NMPC reached the goal every time while the filtered baselines stalled, and that comes from the horizon, not from better tracking.

Two: preview helps where the reference changes, with stops, varying curvature or known delay; well-tuned classical laws are just as good on constant curvature and more robust to wheel asymmetry.

Three: it runs in real time with a large margin, and one tested package runs from simulation to the robot.

[Optional: play the 21-second teaser.]""")

# ================================================================ 17 Thank you
s = prs.slides.add_slide(BLANK)
PAGE[0] += 1
s.background.fill.solid()
s.background.fill.fore_color.rgb = rgb(NAVY)
textbox(s, 36, 150, 648, 50, "THANK YOU", size=34, color=WHITE, font=HEAD, bold=True, align="c")
textbox(s, 36, 204, 648, 22, "Questions?", size=15, color=PALE, align="c")
textbox(s, 36, 350, 648, 16, "Rishang Yadav  ·  B23173  ·  AR-521 Control for Robotic Systems  ·  IIT Mandi", size=9, color=PALE, align="c")
notes(s, """[0:10]
Thank you. I'm happy to take questions.

Likely questions:
- Why not a terminal set? It can make the problem infeasible near obstacles; I verified convergence empirically instead.
- Why does the CBF-QP filter deadlock? It is minimally invasive and one step ahead: it removes only the unsafe component of the nominal command, which still points at the reference behind the obstacle.
- Hardware accuracy? Not claimed: demonstration laps only, errors against odometry, no ground truth.""")

prs.save(OUT)
print("saved", OUT, "slides:", len(prs.slides))
