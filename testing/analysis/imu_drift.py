"""Four IMUs: uncorrected gyroscope integration + 3D animation.

Usage: python imu_drift.py [run.csv]
Install plotting dependency: python -m pip install matplotlib
Set USE_MAHONY = True only after implementing the Mahony TODO below.
"""

import math
import sys
from bisect import bisect_right
from pathlib import Path

USE_MAHONY = False
FPS = 30
PLAYBACK_SPEED = 1.0


def read_csv(filename):
    # Keep the original list-of-lists structure.
    raw_data = open(filename, "r", encoding="utf-8-sig")
    raw_data_list = []
    for line in raw_data:
        if not line.strip():
            continue
        temp_line = []
        for w in line.strip().split(","):
            try:
                temp_line.append(float(w))
            except ValueError:
                temp_line.append(w)
        raw_data_list.append(temp_line)
    raw_data.close()
    if not raw_data_list:
        raise ValueError("CSV is empty")
    expected = ["Time (s)", "Node", "Seq", "ax (g)", "ay (g)",
                "az (g)", "gx (dps)", "gy (dps)", "gz (dps)"]
    if raw_data_list[0][:9] != expected:
        raise ValueError("Unexpected CSV header: " + str(raw_data_list[0]))
    return raw_data_list


class IMU:
    def __init__(self, raw_num: list):
        self.raw_num = raw_num
        self.q = [1.0, 0.0, 0.0, 0.0]  # [w, x, y, z], body -> world
        self.q_new = [0.0, 0.0, 0.0, 0.0]
        self.integral_error = [0.0, 0.0, 0.0]
        self.filtered_data = []  # reserved for your Mahony experiment
        self.times = []
        self.q_history = []

    def mahony_feedback(self, gyro, acc, interval):
        """TODO: implement Mahony feedback yourself.

        gyro: average angular velocity in rad/s, body frame
        acc: current accelerometer reading in g, body frame
        interval: elapsed time in seconds
        self.q: previous unit quaternion, body -> world
        self.integral_error: persistent, independent for each IMU

        Return corrected angular velocity [gx, gy, gz] in rad/s.
        This function is NOT called in the uncorrected baseline.
        """
        # TODO: derive and implement the feedback here.
        raise NotImplementedError("Mahony feedback is left for you to implement")

    def q_updata(self, i, use_mahony=False):
        g = self.raw_num[i][6:9]
        g_last = self.raw_num[i-1][6:9]
        interval = self.raw_num[i][0] - self.raw_num[i-1][0]
        if interval <= 0:
            raise ValueError(f"Non-increasing timestamp at row {i}")

        # Trapezoidal average, converted from deg/s to rad/s.
        g_avg = []
        for j in range(3):
            g_avg.append((g_last[j] + g[j]) / 2 * math.pi / 180)

        # ===== YOUR MAHONY INSERTION POINT =====
        if use_mahony:
            acc = self.raw_num[i][3:6]
            g_avg = self.mahony_feedback(g_avg, acc, interval)
        # =======================================

        rotation = []
        for w in g_avg:
            rotation.append(w * interval)

        # Your first-order small-angle method: change in quaternion.
        # q_new = q + q * [0, rotation / 2]
        change_q = [0, rotation[0]/2, rotation[1]/2, rotation[2]/2]

        # Hamilton product, using the OLD quaternion for every component.
        self.q_new[0] = self.q[0] - self.q[1]*change_q[1] - self.q[2]*change_q[2] - self.q[3]*change_q[3]
        self.q_new[1] = self.q[1] + self.q[0]*change_q[1] + self.q[2]*change_q[3] - self.q[3]*change_q[2]
        self.q_new[2] = self.q[2] + self.q[0]*change_q[2] - self.q[1]*change_q[3] + self.q[3]*change_q[1]
        self.q_new[3] = self.q[3] + self.q[0]*change_q[3] + self.q[1]*change_q[2] - self.q[2]*change_q[1]

        norm = 0
        for w in self.q_new:
            norm += w**2
        norm = math.sqrt(norm)
        for j in range(4):
            self.q_new[j] = self.q_new[j] / norm

        self.q = self.q_new.copy()
        return self.q

    def process_data(self, use_mahony=False):
        # Reset so repeated experiments start from the same initial condition.
        self.q = [1.0, 0.0, 0.0, 0.0]
        self.q_new = [0.0, 0.0, 0.0, 0.0]
        self.integral_error = [0.0, 0.0, 0.0]
        self.times = [row[0] for row in self.raw_num]
        self.q_history = [self.q.copy()]
        for i in range(1, len(self.raw_num)):
            self.q_updata(i, use_mahony)
            self.q_history.append(self.q.copy())
        return self.q_history

    def quaternion_at(self, time):
        # Last sample at or before the shared display time.
        index = max(0, bisect_right(self.times, time) - 1)
        return self.q_history[index]


def load_imus(filename, use_mahony=False):
    raw_data_list = read_csv(filename)
    raw_1, raw_2, raw_3, raw_4 = [], [], [], []
    for line in raw_data_list[1:]:
        if line[1] == 1:
            raw_1.append(line)
        elif line[1] == 2:
            raw_2.append(line)
        elif line[1] == 3:
            raw_3.append(line)
        elif line[1] == 4:
            raw_4.append(line)

    imus = [IMU(raw_1), IMU(raw_2), IMU(raw_3), IMU(raw_4)]
    for imu in imus:
        if not imu.raw_num:
            raise ValueError("Missing samples for one of the four IMUs")
        imu.process_data(use_mahony)
    return imus


# ---------- Visualization (not part of the filter) ----------


def rotation_matrix(q):
    # Hamilton unit quaternion, active rotation body -> world.
    w, x, y, z = q
    return [
        [1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
        [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
        [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]
    ]


def drift_angle(q):
    # Principal angle (0..180 deg) relative to the identity quaternion.
    return math.degrees(2 * math.acos(min(1.0, abs(q[0]))))


def animate(imus, use_mahony=False):
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
    from matplotlib.widgets import Slider, Button
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    fig = plt.figure(figsize=(11, 8))

    # Press + / - to grow or shrink the window by 10% while it runs.
    def on_key(event):
        w, h = fig.get_size_inches()
        if event.key == "+":
            fig.set_size_inches(w * 1.1, h * 1.1, forward=True)
        elif event.key == "-":
            fig.set_size_inches(w / 1.1, h / 1.1, forward=True)

    fig.canvas.mpl_connect("key_press_event", on_key)
    fig.subplots_adjust(left=0.02, right=0.98, bottom=0.03, top=0.90,
                        wspace=0.01, hspace=0.16)
    mode = "Mahony" if use_mahony else "GYRO ONLY - no bias correction"
    title = fig.suptitle(mode, fontsize=15)
    objects = []
    vertices = [[x, y, z] for x in (-0.75, 0.75)
                for y in (-0.48, 0.48) for z in (-0.12, 0.12)]
    faces = [[0, 1, 3, 2], [4, 5, 7, 6], [0, 1, 5, 4],
             [2, 3, 7, 6], [0, 2, 6, 4], [1, 3, 7, 5]]
    colors = ["#d55e00", "#009e73", "#0072b2"]
    for i in range(4):
        ax = fig.add_subplot(2, 2, i+1, projection="3d")
        ax.set(xlim=(-1.1, 1.1), ylim=(-1.1, 1.1), zlim=(-1.1, 1.1),
               xlabel="World X", ylabel="World Y", zlabel="World Z")
        ax.set_box_aspect((1, 1, 1))
        ax.view_init(elev=25, azim=-55)
        body = Poly3DCollection([], facecolors="#8bbab0", edgecolors="#203a44",
                                linewidths=0.8, alpha=0.72)
        ax.add_collection3d(body)
        axes_lines = [ax.plot([], [], [], color=c, lw=2.5)[0] for c in colors]
        tip_labels = [ax.text(0, 0, 0, name, color=c, fontsize=10)
                      for name, c in zip("XYZ", colors)]
        objects.append((ax, body, axes_lines, tip_labels))

    t_start = min(imu.times[0] for imu in imus)
    t_end = max(imu.times[-1] for imu in imus)
    duration = t_end - t_start
    step = PLAYBACK_SPEED / FPS

    # A shared timeline for all four IMUs, in recorded seconds.
    slider_ax = fig.add_axes([0.15, 0.055, 0.52, 0.035])
    progress = Slider(slider_ax, "Time (s)", 0.0,
                      duration if duration > 0 else 1.0,
                      valinit=0.0, valfmt="%.2f s")
    if duration == 0:
        progress.set_active(False)

    button_ax = fig.add_axes([0.85, 0.045, 0.11, 0.055])
    play_button = Button(button_ax, "Pause")
    elapsed = 0.0
    playing = True

    def render(elapsed):
        # Synchronize the slider without triggering its seek callback.
        if progress.val != elapsed:
            progress.eventson = False
            progress.drawon = False
            try:
                progress.set_val(elapsed)
            finally:
                progress.eventson = True
                progress.drawon = True
        progress.valtext.set_text(f"{elapsed:.2f} / {duration:.2f} s")
        time = t_start + elapsed
        title.set_text(f"{mode} | t = {elapsed:.2f} s")
        artists = [title]
        for i, (ax, body, axes_lines, tip_labels) in enumerate(objects):
            q = imus[i].quaternion_at(time)
            r = rotation_matrix(q)
            transformed = [[sum(r[k][j]*v[j] for j in range(3)) for k in range(3)]
                           for v in vertices]
            body.set_verts([[transformed[j] for j in face] for face in faces])
            for j in range(3):
                tip = [r[k][j] * 0.99 for k in range(3)]
                axes_lines[j].set_data_3d([0, tip[0]], [0, tip[1]], [0, tip[2]])
                tip_labels[j].set_position_3d(tuple(tip))
            ax.set_title(f"IMU {i+1} | relative angle: {drift_angle(q):.2f} deg")
            artists.extend([body, *axes_lines, *tip_labels])
        return artists

    def seek(value):
        nonlocal elapsed
        elapsed = max(0.0, min(float(value), duration))
        render(elapsed)
        fig.canvas.draw_idle()

    def update(_frame):
        nonlocal elapsed
        # Do not advance while the user is dragging the slider.
        if playing and not progress.drag_active:
            if elapsed >= duration:
                elapsed = 0.0
            else:
                elapsed = min(elapsed + step, duration)
        return render(elapsed)

    progress.on_changed(seek)
    animation = FuncAnimation(fig, update, init_func=lambda: render(elapsed),
                              interval=1000/FPS, blit=False,
                              cache_frame_data=False)

    def toggle_play(_event):
        nonlocal playing
        playing = not playing
        if playing:
            play_button.label.set_text("Pause")
            animation.resume()
        else:
            play_button.label.set_text("Play")
            animation.pause()
        fig.canvas.draw_idle()

    play_button.on_clicked(toggle_play)
    # Keep the widgets alive even if the backend uses a nonblocking window.
    animation._playback_widgets = (progress, play_button)
    plt.show()
    return animation


if __name__ == "__main__":
    filename = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).with_name("run.csv")
    imus = load_imus(filename, USE_MAHONY)
    for i, imu in enumerate(imus, 1):
        print(f"IMU {i}: {len(imu.times)} samples, final quaternion = {imu.q}, "
              f"relative angle = {drift_angle(imu.q):.2f} deg")
    animate(imus, USE_MAHONY)
