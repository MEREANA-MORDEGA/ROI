import math
import random
import tkinter as tk
from tkinter import ttk


def torus_delta(a, b, size):
    """Кратчайшее направленное расстояние от a до b на торе (с замыканием краёв)."""
    d = b - a
    if d > size / 2:
        d -= size
    elif d < -size / 2:
        d += size
    return d



class BaseRobot:

    def __init__(self, grid_size):
        self.grid_size = grid_size
        self.x = random.uniform(0, grid_size)
        self.y = random.uniform(0, grid_size)
        self.heading = random.uniform(0, 360)

    def move_forward(self):
        rad = math.radians(self.heading)
        self.x = (self.x + math.cos(rad)) % self.grid_size
        self.y = (self.y + math.sin(rad)) % self.grid_size


class RandomWalkRobot(BaseRobot):

    def step(self):
        self.heading = (
            self.heading + random.uniform(0, 50) - random.uniform(0, 50)
        ) % 360
        self.move_forward()


class BoidRobot(BaseRobot):

    def step(
        self,
        robots,
        vision_radius,
        min_sep,
        w_sep,
        w_align,
        w_coh,
        noise_deg=10.0,
    ):
        rad = math.radians(self.heading)
        vx, vy = math.cos(rad), math.sin(rad)

        sep_x, sep_y = 0.0, 0.0
        align_x, align_y = 0.0, 0.0
        coh_x, coh_y = 0.0, 0.0
        neighbors = 0

        for other in robots:
            if other is self:
                continue
            dx = torus_delta(self.x, other.x, self.grid_size)
            dy = torus_delta(self.y, other.y, self.grid_size)
            dist = math.hypot(dx, dy)

            if 0 < dist <= vision_radius:
                neighbors += 1
                o_rad = math.radians(other.heading)
                align_x += math.cos(o_rad)
                align_y += math.sin(o_rad)

                coh_x += dx
                coh_y += dy

                if dist < min_sep:
                    sep_x -= dx / dist
                    sep_y -= dy / dist

        if neighbors > 0:
            align_x /= neighbors
            align_y /= neighbors
            coh_x /= neighbors
            coh_y /= neighbors

            steer_x = vx + w_sep * sep_x + w_align * align_x + w_coh * coh_x
            steer_y = vy + w_sep * sep_y + w_align * align_y + w_coh * coh_y

            if math.hypot(steer_x, steer_y) > 1e-6:
                target_heading = math.degrees(math.atan2(steer_y, steer_x))
                diff = (target_heading - self.heading + 540) % 360 - 180
                diff = max(-35.0, min(35.0, diff))
                self.heading = (self.heading + diff) % 360

        self.heading = (
            self.heading + random.uniform(-noise_deg, noise_deg)
        ) % 360
        self.move_forward()


class BacterialRobot(BaseRobot):

    def __init__(self, grid_size):
        super().__init__(grid_size)
        self.swim_count = 0
        self.found_prev = False

    def step(self, found_now, max_swim_steps, tumble_angle):
        if found_now:
            if self.swim_count < max_swim_steps:
                self.swim_count += 1
            else:
                self.tumble(tumble_angle)
        else:
            if self.found_prev and self.swim_count < max_swim_steps:
                self.swim_count += 1
            else:
                self.tumble(tumble_angle)

        self.found_prev = found_now
        self.move_forward()

    def tumble(self, tumble_angle):
        delta = random.uniform(-tumble_angle, tumble_angle)
        if abs(delta) < 15:
            delta = 45 if random.random() < 0.5 else -45
        self.heading = (self.heading + delta) % 360
        self.swim_count = 0


class StochasticGradientRobot(BaseRobot):

    def _local_trash_density(self, trash, px, py, patch_radius=1):
        gx = int(px) % self.grid_size
        gy = int(py) % self.grid_size
        score = 0.0
        for dy in range(-patch_radius, patch_radius + 1):
            for dx in range(-patch_radius, patch_radius + 1):
                nx = (gx + dx) % self.grid_size
                ny = (gy + dy) % self.grid_size
                if trash[ny][nx]:
                    dist = math.hypot(dx, dy)
                    score += 1.0 / (1.0 + dist)
        return score

    def step(self, trash, sensor_radius, grad_weight, noise_weight):
        probe_angle = random.uniform(0, 2 * math.pi)
        dx = math.cos(probe_angle) * sensor_radius
        dy = math.sin(probe_angle) * sensor_radius

        f_plus = self._local_trash_density(trash, self.x + dx, self.y + dy)
        f_minus = self._local_trash_density(trash, self.x - dx, self.y - dy)

        diff = f_plus - f_minus
        grad_x = diff * math.cos(probe_angle)
        grad_y = diff * math.sin(probe_angle)

        cur_rad = math.radians(self.heading)
        cur_x, cur_y = math.cos(cur_rad), math.sin(cur_rad)

        noise_rad = random.uniform(0, 2 * math.pi)
        noise_x, noise_y = math.cos(noise_rad), math.sin(noise_rad)

        if abs(diff) < 1e-6:
            move_x = 0.7 * cur_x + noise_weight * noise_x
            move_y = 0.7 * cur_y + noise_weight * noise_y
        else:
            move_x = (
                0.3 * cur_x + grad_weight * grad_x + 0.2 * noise_weight * noise_x
            )
            move_y = (
                0.3 * cur_y + grad_weight * grad_y + 0.2 * noise_weight * noise_y
            )

        if math.hypot(move_x, move_y) > 1e-6:
            self.heading = math.degrees(math.atan2(move_y, move_x)) % 360

        self.move_forward()


class BaseSimulationWindow:

    def __init__(self, parent, title, robot_color, plot_color):
        self.win = tk.Toplevel(parent)
        self.win.title(title)
        self.win.resizable(False, False)
        self.win.protocol("WM_DELETE_WINDOW", self.on_close)

        self.robot_color = robot_color
        self.plot_color = plot_color

        self.grid_size = 33
        self.cell_size = 14
        self.canvas_size = self.grid_size * self.cell_size

        self.running = False
        self.after_id = None
        self.ticks = 0
        self.trash = []
        self.robots = []
        self.history = []

        self._build_base_ui()
        self.setup()

    def on_close(self):
        self.running = False
        if self.after_id is not None:
            self.win.after_cancel(self.after_id)
        self.win.destroy()

    def add_slider(self, parent, label, from_, to_, default, is_int=True):
        frame = ttk.Frame(parent)
        frame.pack(fill="x", pady=(0, 3))
        ttk.Label(frame, text=label).pack(side="left")

        var = tk.DoubleVar(value=default)
        fmt = lambda v: str(int(float(v))) if is_int else f"{float(v):.1f}"
        val_lbl = ttk.Label(frame, text=fmt(default))
        val_lbl.pack(side="right")

        scale = ttk.Scale(
            parent,
            from_=from_,
            to=to_,
            variable=var,
            command=lambda v: val_lbl.config(text=fmt(v)),
        )
        scale.pack(fill="x", pady=(0, 6))
        return var

    def _build_base_ui(self):
        main_frame = ttk.Frame(self.win, padding=10)
        main_frame.grid(row=0, column=0)

        self.left_panel = ttk.Frame(main_frame)
        self.left_panel.grid(row=0, column=0, padx=(0, 10), sticky="n")

        # Кнопки управления
        btn_frame = ttk.Frame(self.left_panel)
        btn_frame.pack(fill="x", pady=(0, 8))
        ttk.Button(btn_frame, text="Setup (Сброс)", command=self.setup).pack(
            side="left", expand=True, fill="x", padx=(0, 5)
        )
        ttk.Button(btn_frame, text="Go / Пауза", command=self.toggle_run).pack(
            side="left", expand=True, fill="x"
        )

        # Общие параметры среды
        self.num_robots_var = self.add_slider(
            self.left_panel, "Количество роботов:", 1, 100, 43, True
        )
        self.trash_density_var = self.add_slider(
            self.left_panel, "Плотность мусора (%):", 5, 90, 25, True
        )

        # Выбор режима генерации мусора (доступно во всех моделях для честного сравнения)
        mode_frame = ttk.Frame(self.left_panel)
        mode_frame.pack(fill="x", pady=(0, 6))
        ttk.Label(mode_frame, text="Распределение мусора:").pack(anchor="w")
        self.trash_mode_var = tk.StringVar(value="clusters")
        row_radio = ttk.Frame(mode_frame)
        row_radio.pack(fill="x")
        ttk.Radiobutton(
            row_radio,
            text="Кластеры",
            variable=self.trash_mode_var,
            value="clusters",
            command=self.setup,
        ).pack(side="left", padx=(0, 10))
        ttk.Radiobutton(
            row_radio,
            text="Случайно",
            variable=self.trash_mode_var,
            value="random",
            command=self.setup,
        ).pack(side="left")

        # Уникальные параметры конкретной модели (переопределяется в наследниках)
        self.build_specific_controls(self.left_panel)

        # Мониторы
        info_frame = ttk.LabelFrame(
            self.left_panel, text="Показатели", padding=6
        )
        info_frame.pack(fill="x", pady=(0, 8))

        self.lbl_ticks = ttk.Label(
            info_frame, text="Шаги (Ticks): 0", font=("Arial", 10, "bold")
        )
        self.lbl_ticks.pack(anchor="w")

        self.lbl_remaining = ttk.Label(
            info_frame, text="Осталось мусора: 0", font=("Arial", 10, "bold")
        )
        self.lbl_remaining.pack(anchor="w", pady=(2, 0))

        # График динамики уборки
        self.plot_width = 250
        self.plot_height = 110
        self.plot_canvas = tk.Canvas(
            self.left_panel,
            width=self.plot_width,
            height=self.plot_height,
            bg="white",
            highlightthickness=1,
            highlightbackground="#999",
        )
        self.plot_canvas.pack()

        # Поле симуляции
        self.world_canvas = tk.Canvas(
            main_frame,
            width=self.canvas_size,
            height=self.canvas_size,
            bg="black",
            highlightthickness=1,
            highlightbackground="#555",
        )
        self.world_canvas.grid(row=0, column=1)

    def build_specific_controls(self, parent):
        pass

    def create_robots(self, n_robots):
        raise NotImplementedError

    def step_simulation(self):
        raise NotImplementedError

    def _generate_trash(self, density):
        grid = [
            [False for _ in range(self.grid_size)]
            for _ in range(self.grid_size)
        ]
        if self.trash_mode_var.get() == "random":
            for y in range(self.grid_size):
                for x in range(self.grid_size):
                    if random.randint(0, 99) < density:
                        grid[y][x] = True
        else:
            target_cells = int(self.grid_size * self.grid_size * density / 100)
            centers = [
                (
                    random.randint(0, self.grid_size - 1),
                    random.randint(0, self.grid_size - 1),
                )
                for _ in range(6)
            ]
            placed = 0
            attempts = 0
            while placed < target_cells and attempts < target_cells * 30:
                attempts += 1
                cx, cy = random.choice(centers)
                x = int(random.gauss(cx, 2.5)) % self.grid_size
                y = int(random.gauss(cy, 2.5)) % self.grid_size
                if not grid[y][x]:
                    grid[y][x] = True
                    placed += 1
        return grid

    def setup(self):
        self.running = False
        if self.after_id is not None:
            self.win.after_cancel(self.after_id)
            self.after_id = None

        self.ticks = 0
        density = int(self.trash_density_var.get())
        n_robots = int(self.num_robots_var.get())

        self.trash = self._generate_trash(density)
        self.robots = self.create_robots(n_robots)
        self.history = [self.count_trash()]

        self.update_stats()
        self.draw_world()
        self.draw_plot()

    def count_trash(self):
        return sum(sum(row) for row in self.trash)

    def toggle_run(self):
        if self.count_trash() == 0:
            return
        self.running = not self.running
        if self.running:
            self.loop()

    def loop(self):
        if not self.running:
            return
        if self.count_trash() == 0:
            self.running = False
            return

        self.step_simulation()

        self.ticks += 1
        self.history.append(self.count_trash())

        self.update_stats()
        self.draw_world()
        self.draw_plot()

        self.after_id = self.win.after(30, self.loop)

    def update_stats(self):
        self.lbl_ticks.config(text=f"Шаги (Ticks): {self.ticks}")
        self.lbl_remaining.config(
            text=f"Осталось мусора: {self.count_trash()}"
        )

    def draw_world(self):
        self.world_canvas.delete("all")
        cs = self.cell_size

        for y in range(self.grid_size):
            for x in range(self.grid_size):
                if self.trash[y][x]:
                    self.world_canvas.create_rectangle(
                        x * cs,
                        y * cs,
                        (x + 1) * cs,
                        (y + 1) * cs,
                        fill="#8B4513",
                        outline="",
                    )

        for r in self.robots:
            cx = r.x * cs
            cy = r.y * cs
            rad = math.radians(r.heading)
            size = cs * 0.6

            p1 = (cx + math.cos(rad) * size, cy + math.sin(rad) * size)
            p2 = (
                cx + math.cos(rad + 2.4) * size * 0.8,
                cy + math.sin(rad + 2.4) * size * 0.8,
            )
            p3 = (
                cx + math.cos(rad - 2.4) * size * 0.8,
                cy + math.sin(rad - 2.4) * size * 0.8,
            )

            self.world_canvas.create_polygon(
                p1, p2, p3, fill=self.robot_color, outline="white", width=1
            )

    def draw_plot(self):
        self.plot_canvas.delete("all")
        if len(self.history) < 2:
            return

        max_y = max(self.history[0], 1)
        max_x = max(len(self.history) - 1, 1)
        w = self.plot_width - 10
        h = self.plot_height - 10

        points = []
        for i, val in enumerate(self.history):
            px = 5 + (i / max_x) * w
            py = 5 + h - (val / max_y) * h
            points.extend([px, py])

        self.plot_canvas.create_line(points, fill=self.plot_color, width=2)



class RandomWalkWindow(BaseSimulationWindow):

    def __init__(self, parent):
        super().__init__(
            parent,
            "Модель 1: Случайное блуждание (Random Walk)",
            "cyan",
            "#0284C7",
        )

    def create_robots(self, n_robots):
        return [RandomWalkRobot(self.grid_size) for _ in range(n_robots)]

    def step_simulation(self):
        for robot in self.robots:
            robot.step()
            gx = int(robot.x) % self.grid_size
            gy = int(robot.y) % self.grid_size
            if self.trash[gy][gx]:
                self.trash[gy][gx] = False


class ReynoldsWindow(BaseSimulationWindow):

    def __init__(self, parent):
        super().__init__(
            parent, "Модель 2: Модель Рейнолдса (Boids)", "lime", "#16A34A"
        )

    def build_specific_controls(self, parent):
        box = ttk.LabelFrame(
            parent, text="Параметры Рейнолдса (Boids)", padding=6
        )
        box.pack(fill="x", pady=(2, 8))
        self.vision_var = self.add_slider(
            box, "Радиус обзора:", 1.0, 10.0, 5.0, False
        )
        self.sep_dist_var = self.add_slider(
            box, "Мин. дистанция:", 0.5, 5.0, 2.0, False
        )
        self.w_sep_var = self.add_slider(
            box, "Вес разделения (Sep):", 0.0, 3.0, 1.5, False
        )
        self.w_align_var = self.add_slider(
            box, "Вес выравнивания (Align):", 0.0, 3.0, 1.0, False
        )
        self.w_coh_var = self.add_slider(
            box, "Вес сплочённости (Coh):", 0.0, 3.0, 0.5, False
        )

    def create_robots(self, n_robots):
        return [BoidRobot(self.grid_size) for _ in range(n_robots)]

    def step_simulation(self):
        vision = self.vision_var.get()
        min_sep = self.sep_dist_var.get()
        w_sep = self.w_sep_var.get()
        w_align = self.w_align_var.get()
        w_coh = self.w_coh_var.get()

        for robot in self.robots:
            robot.step(self.robots, vision, min_sep, w_sep, w_align, w_coh)
            gx = int(robot.x) % self.grid_size
            gy = int(robot.y) % self.grid_size
            if self.trash[gy][gx]:
                self.trash[gy][gx] = False


class BacterialWindow(BaseSimulationWindow):

    def __init__(self, parent):
        super().__init__(
            parent, "Модель 3: Бактериальный поиск (BFO)", "yellow", "#D97706"
        )

    def build_specific_controls(self, parent):
        box = ttk.LabelFrame(
            parent, text="Параметры бактериального поиска", padding=6
        )
        box.pack(fill="x", pady=(2, 8))
        self.swim_steps_var = self.add_slider(
            box, "Макс. длина плавания (Ns):", 1, 15, 5, True
        )
        self.tumble_angle_var = self.add_slider(
            box, "Макс. угол кувыркания (°):", 30, 180, 140, True
        )

    def create_robots(self, n_robots):
        return [BacterialRobot(self.grid_size) for _ in range(n_robots)]

    def step_simulation(self):
        max_swim = int(self.swim_steps_var.get())
        tumble_angle = float(self.tumble_angle_var.get())

        for robot in self.robots:
            gx = int(robot.x) % self.grid_size
            gy = int(robot.y) % self.grid_size
            found_now = self.trash[gy][gx]
            if found_now:
                self.trash[gy][gx] = False
            robot.step(found_now, max_swim, tumble_angle)


class StochasticGradientWindow(BaseSimulationWindow):

    def __init__(self, parent):
        super().__init__(
            parent,
            "Модель 4: Метод стохастического градиента (SPSA)",
            "magenta",
            "#9333EA",
        )

    def build_specific_controls(self, parent):
        box = ttk.LabelFrame(
            parent, text="Параметры градиентного поиска", padding=6
        )
        box.pack(fill="x", pady=(2, 8))
        self.sensor_radius_var = self.add_slider(
            box, "Радиус пробы (сенсор):", 1.0, 6.0, 2.5, False
        )
        self.grad_weight_var = self.add_slider(
            box, "Вес градиента (шаг):", 0.5, 5.0, 2.5, False
        )
        self.noise_weight_var = self.add_slider(
            box, "Уровень шума (поиск):", 0.1, 2.0, 0.8, False
        )

    def create_robots(self, n_robots):
        return [
            StochasticGradientRobot(self.grid_size) for _ in range(n_robots)
        ]

    def step_simulation(self):
        sensor_r = self.sensor_radius_var.get()
        grad_w = self.grad_weight_var.get()
        noise_w = self.noise_weight_var.get()

        for robot in self.robots:
            robot.step(self.trash, sensor_r, grad_w, noise_w)
            gx = int(robot.x) % self.grid_size
            gy = int(robot.y) % self.grid_size
            if self.trash[gy][gx]:
                self.trash[gy][gx] = False



class SwarmLauncherApp:

    def __init__(self, root):
        self.root = root
        self.root.title("Роевой интеллект — Коллективная уборка территории")
        self.root.resizable(False, False)

        container = ttk.Frame(self.root, padding=20)
        container.pack(fill="both", expand=True)

        ttk.Label(
            container,
            text="Моделирование роевой робототехники",
            font=("Arial", 14, "bold"),
        ).pack(pady=(0, 4))

        ttk.Label(
            container,
            text="По материалам книги Н. М. Ершова «Введение в распределенное моделирование»\nВыберите модель для запуска (можно открывать несколько окон подряд):",
            justify="center",
            foreground="#444",
        ).pack(pady=(0, 16))

        models = [
            (
                "1. Модель случайного блуждания (Random Walk)",
                "Базовое хаотичное движение роботов без координации и памяти",
                lambda: RandomWalkWindow(self.root),
            ),
            (
                "2. Модель Рейнолдса (Boids)",
                "Стайное управление: разделение, выравнивание курса и сплочённость",
                lambda: ReynoldsWindow(self.root),
            ),
            (
                "3. Алгоритм бактериального поиска (BFO)",
                "Хемотаксис: чередование прямого плавания по мусору и кувырканий",
                lambda: BacterialWindow(self.root),
            ),
            (
                "4. Метод стохастического градиента (SPSA)",
                "Двухточечная градиентная оценка плотности мусора со случайным шумом",
                lambda: StochasticGradientWindow(self.root),
            ),
        ]

        for title, desc, command in models:
            card = ttk.LabelFrame(container, text=title, padding=10)
            card.pack(fill="x", pady=(0, 10))

            ttk.Label(card, text=desc, foreground="#333").pack(
                side="left", padx=(0, 15)
            )
            ttk.Button(card, text="Открыть модель", command=command).pack(
                side="right"
            )


if __name__ == "__main__":
    root = tk.Tk()
    app = SwarmLauncherApp(root)
    root.mainloop()
