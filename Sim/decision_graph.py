"""Live MCDA decision graph shown in a separate SDL2/Pygame window."""

import pygame
from pygame._sdl2 import Renderer, Texture, Window


class DecisionGraphWindow:
    SIZE = (1200, 820)
    REFRESH_MS = 100

    def __init__(self):
        self.window = Window(
            "Robot MCDA Decision Graph",
            size=self.SIZE,
            resizable=True,
        )
        self.renderer = Renderer(self.window, accelerated=0)
        self.closed = False
        self._last_draw_ms = -self.REFRESH_MS
        self._font = pygame.font.SysFont("consolas", 14)
        self._small = pygame.font.SysFont("consolas", 11)
        self._title = pygame.font.SysFont("consolas", 20, bold=True)

    def handle_event(self, event):
        if (not self.closed and event.type == pygame.WINDOWCLOSE
                and getattr(event, "window", None) == self.window.id):
            self.close()

    def close(self):
        if not self.closed:
            self.window.destroy()
            self.closed = True

    def draw(self, robots, coordinator):
        if self.closed:
            return
        now = pygame.time.get_ticks()
        if now - self._last_draw_ms < self.REFRESH_MS:
            return
        self._last_draw_ms = now

        width, height = self.SIZE
        canvas = pygame.Surface(self.SIZE)
        canvas.fill((18, 21, 30))
        self._draw_header(canvas, width)

        card_top = 154
        card_height = 124
        for index, robot in enumerate(robots):
            y = card_top + index * (card_height + 8)
            if y + card_height > height - 12:
                break
            self._draw_robot_card(
                canvas, robot,
                coordinator.decision_details.get(robot.id),
                y, card_height,
            )

        texture = Texture.from_surface(self.renderer, canvas)
        self.renderer.clear()
        texture.draw()
        self.renderer.present()

    def _draw_header(self, surface, width):
        title = self._title.render(
            "MULTI-CRITERIA DECISION GRAPH  |  LIVE ROBOT ACTIONS",
            True, (235, 240, 250))
        surface.blit(title, (22, 16))

        nodes = [
            (22, 58, 210, 66, "ROBOT + HUMAN CONTEXT", (45, 79, 108)),
            (282, 58, 410, 66, "SAFETY     URGENCY     TRAFFIC", (85, 67, 111)),
            (748, 58, 180, 66, "WEIGHTED MCDA", (112, 83, 39)),
            (976, 58, 202, 66, "ROBOT ACTION", (42, 105, 76)),
        ]
        for x, y, w, h, label, color in nodes:
            pygame.draw.rect(surface, color, (x, y, w, h), border_radius=8)
            pygame.draw.rect(surface, (150, 165, 185), (x, y, w, h), 1, border_radius=8)
            self._center_text(surface, label, (x + w // 2, y + h // 2), self._small)

        for start, end in (((232, 91), (273, 91)),
                           ((700, 91), (739, 91)),
                           ((936, 91), (967, 91))):
            pygame.draw.line(surface, (160, 178, 200), start, end, 3)
            self._arrowhead(surface, start, end)

        weights = self._small.render(
            "Per robot: nearest-human distance, awareness, route risk -> "
            "candidate scores -> selected speed/path",
            True, (155, 166, 184))
        surface.blit(weights, (22, 132))

    def _draw_robot_card(self, surface, robot, details, y, height):
        card = pygame.Rect(18, y, self.SIZE[0] - 36, height)
        pygame.draw.rect(surface, (29, 34, 46), card, border_radius=9)
        pygame.draw.rect(surface, (62, 72, 91), card, 1, border_radius=9)

        action = details.get("action") if details else robot.mcda_action
        state = robot.state
        color = self._action_color(action)
        label = self._font.render(f"R{robot.id}  {state}", True, (235, 239, 247))
        surface.blit(label, (32, y + 13))
        chosen = self._font.render(action or "WAITING", True, color)
        surface.blit(chosen, (32, y + 38))
        speed = self._small.render(f"speed {robot.speed:.2f} px/frame", True, (170, 182, 200))
        surface.blit(speed, (32, y + 65))

        context = details.get("context") if details else None
        if context:
            distance = context.get("human_distance_m", float("inf"))
            dist_text = "none" if distance == float("inf") else f"{distance:.2f} m"
            facing_text = "yes" if context.get("human_facing") else "no"
            risk = context.get("route_risk", robot.mcda_route_risk)
            self._small_text(surface, f"Human {dist_text} | facing {facing_text}", 220, y + 18)
            self._small_text(surface, f"Selected route risk {risk:.3f}", 220, y + 42)
        else:
            self._small_text(surface, "Waiting for an active task", 220, y + 25)

        candidates = details.get("candidates", []) if details else []
        if not candidates:
            self._small_text(surface, "No MCDA evaluation this frame", 220, y + 66)
            return

        start_x = 448
        panel_w = 176
        for index, candidate in enumerate(candidates[:4]):
            x = start_x + index * (panel_w + 4)
            panel = pygame.Rect(x, y + 10, panel_w, height - 20)
            selected = candidate["id"] == action
            panel_fill = (42, 54, 67) if selected else (34, 39, 51)
            pygame.draw.rect(surface, panel_fill, panel, border_radius=6)
            border = self._action_color(candidate["id"]) if selected else (67, 77, 94)
            pygame.draw.rect(surface, border, panel, 2 if selected else 1, border_radius=6)

            self._small_text(surface, candidate["id"], x + 8, y + 17,
                             self._action_color(candidate["id"]))
            score = candidate.get("score", 0.0)
            self._small_text(surface, f"score {score:.3f}", x + 8, y + 36)
            bar = pygame.Rect(x + 8, y + 55, panel_w - 16, 9)
            pygame.draw.rect(surface, (20, 24, 32), bar, border_radius=4)
            fill = bar.copy()
            fill.width = int(bar.width * max(0.0, min(1.0, score)))
            pygame.draw.rect(surface, self._action_color(candidate["id"]), fill, border_radius=4)
            scores = candidate.get("scores", {})
            self._small_text(
                surface,
                f"S {scores.get('safety', 0):.2f}  U {scores.get('urgency', 0):.2f}  T {scores.get('traffic', 0):.2f}",
                x + 8, y + 71)
            self._small_text(surface, f"risk {candidate.get('risk', 0):.2f}", x + 8, y + 88)

    def _small_text(self, surface, text, x, y, color=(168, 180, 197)):
        surface.blit(self._small.render(text, True, color), (x, y))

    @staticmethod
    def _center_text(surface, text, center, font):
        rendered = font.render(text, True, (241, 244, 250))
        surface.blit(rendered, rendered.get_rect(center=center))

    @staticmethod
    def _arrowhead(surface, start, end):
        pygame.draw.polygon(surface, (160, 178, 200),
                            [(end[0], end[1]), (end[0] - 8, end[1] - 5),
                             (end[0] - 8, end[1] + 5)])

    @staticmethod
    def _action_color(action):
        return {
            "OPT_CRUISE": (82, 198, 132),
            "OPT_SLOW": (244, 196, 88),
            "OPT_DETOUR": (176, 132, 240),
            "OPT_STOP": (244, 104, 104),
            "EMERGENCY_STOP": (255, 76, 76),
            "ROBOT_YIELD": (245, 138, 92),
        }.get(action, (150, 163, 182))
