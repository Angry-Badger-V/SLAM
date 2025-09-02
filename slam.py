import pygame, sys, math, random

def wrap_angle(a):
    while a > math.pi:
        a -= 2*math.pi
    while a < -math.pi:
        a += 2*math.pi
    return a

class RobotSlam:
    def __init__(self):
        self.x, self.y, self.theta = 0.0, 0.0, 0.0  # robot state
        self.landmarks = {}  # id -> (x, y)
        self.path = []       # history

    def predict(self, v, w, dt):
        if abs(w) < 1e-6:
            self.x += v * dt * math.cos(self.theta)
            self.y += v * dt * math.sin(self.theta)
        else:
            self.x += (v/w) * (math.sin(self.theta + w*dt) - math.sin(self.theta))
            self.y += (v/w) * (-math.cos(self.theta + w*dt) + math.cos(self.theta))
            self.theta = wrap_angle(self.theta + w*dt)
        self.path.append((self.x, self.y))

    def update(self, obs_list):
        for (lid, rng, bearing) in obs_list:
            if lid not in self.landmarks:
                # init landmark
                lx = self.x + rng * math.cos(self.theta + bearing)
                ly = self.y + rng * math.sin(self.theta + bearing)
                self.landmarks[lid] = (lx, ly)
            else:
                lx, ly = self.landmarks[lid]
                dx, dy = lx - self.x, ly - self.y
                pr = math.hypot(dx, dy)
                pb = wrap_angle(math.atan2(dy, dx) - self.theta)
                # move landmark toward measurement
                lx -= 0.3 * (pr - rng) * (dx/pr)
                ly -= 0.3 * (pr - rng) * (dy/pr)
                self.landmarks[lid] = (lx, ly)

class Simulator:
    def __init__(self, landmarks):
        self.x, self.y, self.theta = 0.0, 0.0, 0.0
        self.landmarks = landmarks
        self.path = []
        self.motion_noise = 0.05
        self.sensor_noise = 0.1

    def step(self, v, w, dt):
        v += random.gauss(0, self.motion_noise)
        w += random.gauss(0, self.motion_noise/2)
        if abs(w) < 1e-6:
            self.x += v * dt * math.cos(self.theta)
            self.y += v * dt * math.sin(self.theta)
        else:
            self.x += (v/w) * (math.sin(self.theta + w*dt) - math.sin(self.theta))
            self.y += (v/w) * (-math.cos(self.theta + w*dt) + math.cos(self.theta))
            self.theta = wrap_angle(self.theta + w*dt)
        self.path.append((self.x, self.y))

    def sense(self):
        obs = []
        for lid, (lx, ly) in self.landmarks.items():
            dx, dy = lx - self.x, ly - self.y
            r = math.hypot(dx, dy) + random.gauss(0, self.sensor_noise)
            b = wrap_angle(math.atan2(dy, dx) - self.theta + random.gauss(0, self.sensor_noise/2))
            obs.append((lid, r, b))
        return obs

# sliders
class Slider:
    def __init__(self, x, y, w, min_val, max_val, start_val, label):
        self.rect = pygame.Rect(x, y, w, 20)
        self.min_val = min_val
        self.max_val = max_val
        self.value = start_val
        self.knob_x = x + (start_val-min_val)/(max_val-min_val)*w
        self.label = label
        self.dragging = False

    def handle_event(self, e):
        if e.type == pygame.MOUSEBUTTONDOWN:
            if self.rect.collidepoint(e.pos):
                self.dragging = True
        elif e.type == pygame.MOUSEBUTTONUP:
            self.dragging = False
        elif e.type == pygame.MOUSEMOTION and self.dragging:
            relx = min(max(e.pos[0], self.rect.x), self.rect.x+self.rect.w)
            self.knob_x = relx
            t = (relx - self.rect.x) / self.rect.w
            self.value = self.min_val + t*(self.max_val-self.min_val)

    def draw(self, screen, font):
        pygame.draw.rect(screen, (200,200,200), self.rect, 2)
        pygame.draw.circle(screen, (100,100,255), (int(self.knob_x), self.rect.centery), 8)
        text = font.render(f"{self.label}: {self.value:.2f}", True, (0,0,0))
        screen.blit(text, (self.rect.x, self.rect.y-20))

# drawing
def draw(screen, sim, ekf, scale=30, offset=(400,300)):
    screen.fill((255,255,255))
    ox, oy = offset

    # real
    # robot
    tx, ty, tth = sim.x, sim.y, sim.theta
    x, y = int(ox+tx*scale), int(oy-ty*scale)
    pygame.draw.circle(screen, (0,0,255), (x,y), 6)
    pygame.draw.line(screen, (0,0,150), (x,y), (x+15*math.cos(tth), y-15*math.sin(tth)), 2)

    # landmarks
    for (lx, ly) in sim.landmarks.values():
        x, y = int(ox+lx*scale), int(oy-ly*scale)
        pygame.draw.circle(screen, (0,0,0), (x,y), 5)

    # estimates
    # robot
    ex, ey, eth = ekf.x, ekf.y, ekf.theta
    x, y = int(ox+ex*scale), int(oy-ey*scale)
    pygame.draw.circle(screen, (255,0,0), (x,y), 6, 1)
    pygame.draw.line(screen, (150,0,0), (x,y), (x+15*math.cos(eth), y-15*math.sin(eth)), 2)

    # landmarks
    for lid, (lx, ly) in ekf.landmarks.items():
        x, y = int(ox+lx*scale), int(oy-ly*scale)
        pygame.draw.line(screen, (200,0,0), (x-3,y-3), (x+3,y+3), 2)
        pygame.draw.line(screen, (200,0,0), (x-3,y+3), (x+3,y-3), 2)
        lx_true, ly_true = sim.landmarks[lid]
        xt, yt = int(ox+lx_true*scale), int(oy-ly_true*scale)
        pygame.draw.line(screen, (150,150,150), (xt,yt), (x,y), 1)

    # paths
    for (x,y) in sim.path:
        pygame.draw.circle(screen, (0,0,200), (int(ox+x*scale), int(oy-y*scale)), 1)
    for (x,y) in ekf.path:
        pygame.draw.circle(screen, (200,0,0), (int(ox+x*scale), int(oy-y*scale)), 1)

def draw_start_screen(screen, waypoints):
    screen.fill((255,255,255))
    for p in waypoints:
        pygame.draw.circle(screen, (0,150,0), p, 5)
    if len(waypoints) > 1:
        pygame.draw.lines(screen, (0,200,0), False, waypoints, 2)
    font = pygame.font.SysFont(None, 28)
    text = font.render("Click to draw path, ENTER to start", True, (0,0,0))
    screen.blit(text, (20,20))
    pygame.display.flip()

def run():
    pygame.init()
    screen = pygame.display.set_mode((800,600))
    clock = pygame.time.Clock()
    font = pygame.font.SysFont(None, 24)

    # sliders
    sliders = [
        Slider(50, 520, 200, 0.0, 0.2, 0.05, "Motion noise"),
        Slider(300, 520, 200, 0.0, 0.2, 0.1, "Sensor noise")
    ]

    # start screen
    waypoints = []
    start_mode = True
    while start_mode:
        for e in pygame.event.get():
            if e.type == pygame.QUIT: return
            elif e.type == pygame.MOUSEBUTTONDOWN:
                waypoints.append(e.pos)
            elif e.type == pygame.KEYDOWN and e.key == pygame.K_RETURN:
                start_mode = False
        draw_start_screen(screen, waypoints)
        clock.tick(30)

    # convert waypoints from screen coords to world coords
    scale, offset = 30, (400,300)
    path_world = [((px-offset[0])/scale, -(py-offset[1])/scale) for (px,py) in waypoints]

    # random landmarks
    landmarks = {i:(random.uniform(-8, 8), random.uniform(-6, 6)) for i in range(1,7)}
    sim = Simulator(landmarks)
    ekf = RobotSlam()

    running, paused = True, False
    target_idx = 0

    while running:
        for e in pygame.event.get():
            if e.type == pygame.QUIT: running = False
            elif e.type == pygame.KEYDOWN:
                if e.key == pygame.K_ESCAPE: running = False
                elif e.key == pygame.K_SPACE: paused = not paused
            for s in sliders: s.handle_event(e)

        if not paused and path_world:
            # follow waypoints in loop
            tx, ty = path_world[target_idx]
            dx, dy = tx - sim.x, ty - sim.y
            dist = math.hypot(dx, dy)
            angle = math.atan2(dy, dx)
            ang_diff = wrap_angle(angle - sim.theta)

            v = 0.4
            w = 0.8 * ang_diff
            if dist < 0.3:
                target_idx = (target_idx + 1) % len(path_world)

            dt = 0.1
            sim.motion_noise = sliders[0].value
            sim.sensor_noise = sliders[1].value

            ekf.predict(v, w, dt)
            sim.step(v, w, dt)
            ekf.update(sim.sense())

        draw(screen, sim, ekf)
        for s in sliders: s.draw(screen, font)
        pygame.display.flip()
        clock.tick(30)

    pygame.quit(); sys.exit()

if __name__ == "__main__":
    run()
