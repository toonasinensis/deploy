"""Separate-process live joint telemetry; sampling never waits for plotting."""
from collections import deque
import csv
from pathlib import Path
import queue
import time


def show_curves(channel, names, pos_limits, speed_limits, torque_limits, output, iteration):
    import tkinter as tk
    from tkinter import ttk
    import numpy as np
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg

    root = tk.Tk()
    root.title(f'Roban {iteration} | joint pos / vel / torque')
    root.geometry('1500x880')
    status = tk.StringVar(value='Waiting for simulation')
    ttk.Label(root, text='Click a joint row to select curves. Dashed red = configured limits. '
              'Maxima reset on P / R / reference switch.').pack(anchor='w')
    ttk.Label(root, textvariable=status).pack(anchor='w')
    body = ttk.Panedwindow(root, orient='horizontal')
    body.pack(fill='both', expand=True)
    left, right = ttk.Frame(body), ttk.Frame(body)
    body.add(left, weight=3)
    body.add(right, weight=4)
    figure = Figure(figsize=(7, 8), dpi=100)
    axes = figure.subplots(3, 1, sharex=True)
    canvas = FigureCanvasTkAgg(figure, master=left)
    canvas.get_tk_widget().pack(fill='both', expand=True)
    columns = ('joint', 'qmin', 'qmax', 'qlim', 'vmax', 'vlim', 'tmax', 'tlim')
    table = ttk.Treeview(right, columns=columns, show='headings', selectmode='browse')
    for key, label in zip(columns, ('Joint', 'pos min', 'pos max', 'pos limits', '|vel| max', 'vel limit', '|torque| max', 'torque limit')):
        table.heading(key, text=label)
        table.column(key, width=90 if key != 'joint' else 155, stretch=True)
    table.tag_configure('exceeded', foreground='#c52222')
    table.pack(fill='both', expand=True)
    for i, name in enumerate(names):
        table.insert('', 'end', iid=str(i), values=(name,))
    table.selection_set('0')
    table.bind('<<TreeviewSelect>>', lambda event: redraw())
    history = deque(maxlen=10000)
    count = len(names)
    qlo, qhi = np.full(count, np.inf), np.full(count, -np.inf)
    vmax, tmax = np.zeros(count), np.zeros(count)
    pos_limits, speed_limits, torque_limits = map(np.asarray, (pos_limits, speed_limits, torque_limits))
    path = Path(output)
    path.parent.mkdir(parents=True, exist_ok=True)
    stream = path.open('w', newline='')
    writer = csv.writer(stream)
    writer.writerow(['segment', 'mode', 'time_s'] + [f'{kind}/{n}' for kind in ('pos_rad', 'vel_rad_s', 'torque_Nm') for n in names])
    segment, mode, last_draw = 0, 'PD HOLD', 0.

    def redraw():
        if not history:
            return
        selected = table.selection()
        j = int(selected[0]) if selected else 0
        samples = np.asarray(history)
        for k, (ax, label) in enumerate(zip(axes, ('Position [rad]', 'Velocity [rad/s]', 'Torque [Nm]'))):
            ax.clear()
            ax.plot(samples[:, 0], samples[:, 1 + k * count + j], lw=1)
            bounds = pos_limits[j] if k == 0 else (-speed_limits[j], speed_limits[j]) if k == 1 else (-torque_limits[j], torque_limits[j])
            for bound in bounds:
                if np.isfinite(bound):
                    ax.axhline(bound, color='red', ls='--', lw=.8)
            ax.set_ylabel(label)
            ax.grid(alpha=.25)
        axes[0].set_title(names[j])
        axes[-1].set_xlabel('Simulation time [s] (last 20 s)')
        figure.tight_layout()
        canvas.draw_idle()

    def update():
        nonlocal segment, mode, last_draw
        # Drain a bounded batch so closing/selecting remains responsive.
        for _ in range(128):
            try:
                event = channel.get_nowait()
            except queue.Empty:
                break
            if event[0] == 'close':
                root.destroy()
                return
            if event[0] == 'reset':
                segment += 1
                mode = event[1]
                history.clear()
                qlo.fill(np.inf); qhi.fill(-np.inf); vmax.fill(0); tmax.fill(0)
            elif event[0] == 'mode':
                mode = event[1]
            elif event[0] == 'samples':
                values = np.asarray(event[1])
                history.extend(values)
                while history and history[-1][0] - history[0][0] > 20:
                    history.popleft()
                q = values[:, 1:1+count]
                v = values[:, 1+count:1+2*count]
                t = values[:, 1+2*count:]
                np.minimum(qlo, q.min(0), out=qlo)
                np.maximum(qhi, q.max(0), out=qhi)
                np.maximum(vmax, np.abs(v).max(0), out=vmax)
                np.maximum(tmax, np.abs(t).max(0), out=tmax)
                writer.writerows([segment, mode, *row] for row in values)
        now = time.monotonic()
        if now-last_draw >= .25 and history:
            for j, name in enumerate(names):
                exceeded = qlo[j] < pos_limits[j, 0] - .001 or qhi[j] > pos_limits[j, 1] + .001 or vmax[j] > speed_limits[j] + .001 or tmax[j] > torque_limits[j] + .001
                table.item(str(j), values=(name, f'{qlo[j]:.3f}', f'{qhi[j]:.3f}',
                           f'{pos_limits[j, 0]:.2f} / {pos_limits[j, 1]:.2f}',
                           f'{vmax[j]:.2f}', f'{speed_limits[j]:.2f}', f'{tmax[j]:.2f}', f'{torque_limits[j]:.2f}'),
                           tags=('exceeded',) if exceeded else ())
            status.set(f'{mode} | segment {segment} | actual joint torque | red row = limit exceeded | CSV: {path.name}')
            redraw()
            stream.flush()
            last_draw = now
        root.after(60, update)

    root.after(60, update)
    try:
        root.mainloop()
    finally:
        stream.close()
