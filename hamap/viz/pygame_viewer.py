"""Optional Pygame viewer: replay a runner JSONL log, or watch a simulation live.

Draws the risk heatmap, shelves, sensor footprints, humans, robots, planned
paths and keep-out cells. Pygame is imported lazily so ``hamap.core`` and the
headless simulator never depend on it.

Replay:  python -m hamap.viz.pygame_viewer results/smoke/run_....jsonl
Live:    python -m hamap.viz.pygame_viewer --live configs/smoke.yaml
"""

import argparse
import json
from pathlib import Path
from typing import Iterable, Iterator, Optional

import numpy as np

COLORS = {
    "background": (22, 24, 29), "shelf": (70, 74, 84), "footprint": (90, 160, 255),
    "keepout": (255, 100, 100), "path": (80, 200, 255), "human": (255, 235, 80),
    "robot": (60, 255, 140), "text": (245, 245, 245),
}


def load_log(log_path: str | Path) -> tuple[dict, list[dict]]:
    """Return ``(header, frames)`` from a runner JSONL log."""
    header: dict = {}
    frames: list[dict] = []
    for line in Path(log_path).read_text(encoding="utf-8").splitlines():
        if not line:
            continue
        record = json.loads(line)
        if record.get("type") == "header":
            header = record
        else:
            frames.append(record)
    if not frames:
        raise ValueError("run log has no frames")
    return header, frames


def draw_frame(pygame, screen, font, frame: dict, free: Optional[np.ndarray],
               cell_px: int, cell_m: float, label: str) -> None:
    """Render one logged frame (same dict layout as ``Simulation._log``)."""
    screen.fill(COLORS["background"])
    risk = frame["risk"]
    for r, line in enumerate(risk):
        for c, val in enumerate(line):
            rect = (c * cell_px, r * cell_px, cell_px, cell_px)
            if free is not None and not free[r][c]:
                pygame.draw.rect(screen, COLORS["shelf"], rect)
                continue
            v = max(0, min(255, int(float(val) * 255)))
            pygame.draw.rect(screen, (v, int(v * 0.42), 20), rect)
    overlay = pygame.Surface(screen.get_size(), pygame.SRCALPHA)
    for report in frame.get("sensor_reports", []):
        for r, c in report.get("observed_cells", []):
            overlay.fill((*COLORS["footprint"], 45), (c * cell_px, r * cell_px, cell_px, cell_px))
    screen.blit(overlay, (0, 0))
    for r, line in enumerate(frame.get("keepout", [])):
        for c, value in enumerate(line):
            if value:
                pygame.draw.rect(screen, COLORS["keepout"],
                                 (c * cell_px, r * cell_px, cell_px, cell_px), 2)

    def to_px(x: float, y: float) -> tuple[int, int]:
        return int(x / cell_m * cell_px), int(y / cell_m * cell_px)

    for path in frame.get("paths", []):
        points = [(int((c + 0.5) * cell_px), int((r + 0.5) * cell_px)) for r, c in path]
        if len(points) > 1:
            pygame.draw.lines(screen, COLORS["path"], False, points, 2)
    for x, y in frame.get("humans", []):
        pygame.draw.circle(screen, COLORS["human"], to_px(x, y), max(3, cell_px // 4))
    for x, y in frame.get("robots", []):
        pygame.draw.circle(screen, COLORS["robot"], to_px(x, y), max(4, cell_px // 3))
    screen.blit(font.render(label, True, COLORS["text"]), (6, 5))
    pygame.display.flip()


def _view(frames: Iterable[dict], free: Optional[np.ndarray], shape: tuple[int, int],
          cell_m: float, cell_px: int, fps: int, max_frames: Optional[int],
          screenshot: Optional[str], total: Optional[int], loop: bool) -> int:
    import pygame

    pygame.init()
    rows, cols = shape
    screen = pygame.display.set_mode((cols * cell_px, rows * cell_px))
    pygame.display.set_caption("HAMAP viewer")
    font = pygame.font.SysFont("consolas", 16)
    clock = pygame.time.Clock()
    shown = 0
    paused = False
    source: Iterator[dict] = iter(frames)
    buffered: list[dict] = []
    frame: Optional[dict] = None
    try:
        while max_frames is None or shown < max_frames:
            step = False
            for event in pygame.event.get():
                if event.type == pygame.QUIT or (event.type == pygame.KEYDOWN and
                                                 event.key == pygame.K_ESCAPE):
                    return shown
                if event.type == pygame.KEYDOWN and event.key == pygame.K_SPACE:
                    paused = not paused
                if event.type == pygame.KEYDOWN and event.key == pygame.K_RIGHT:
                    step = True
            if frame is None or not paused or step:
                try:
                    frame = next(source)
                    if loop:
                        buffered.append(frame)
                except StopIteration:
                    if not loop or not buffered:
                        break
                    source = iter(buffered)
                    buffered = []
                    continue
            count = f"/{total}" if total else ""
            draw_frame(pygame, screen, font, frame, free, cell_px, cell_m,
                       f"t={frame['t']:.1f}s  frame {shown + 1}{count}  SPACE pause, RIGHT step")
            shown += 1
            clock.tick(fps)
        return shown
    finally:
        if screenshot and frame is not None:
            pygame.image.save(screen, screenshot)
        pygame.quit()


def replay(log_path: str | Path, cell_size_px: int = 24, fps: int = 10,
           max_frames: Optional[int] = None, screenshot: Optional[str] = None,
           loop: bool = True) -> int:
    """Replay a saved run; geometry comes from the log header. Returns frames shown."""
    header, frames = load_log(log_path)
    free = np.asarray(header["free"], bool) if "free" in header else None
    shape = (len(frames[0]["risk"]), len(frames[0]["risk"][0]))
    cell_m = float(header.get("cell_size_m", 0.5))
    return _view(frames, free, shape, cell_m, cell_size_px, fps, max_frames,
                 screenshot, len(frames), loop)


def live(config_path: str | Path, cell_size_px: int = 24, fps: int = 30,
         max_frames: Optional[int] = None, screenshot: Optional[str] = None) -> int:
    """Step a simulation from a runner YAML config and draw every step."""
    import yaml

    from hamap.core.risk import RiskConfig
    from hamap.sim.engine import SimConfig, Simulation
    from hamap.sim.sensor import SensorConfig

    config = yaml.safe_load(Path(config_path).read_text(encoding="utf-8")) or {}
    sim_data = dict(config.get("simulation", {}))
    planners = config.get("planners")
    if planners and "planner" not in sim_data:
        sim_data["planner"] = planners[-1] if "proposed_full" not in planners else "proposed_full"
    sim_data["sensor"] = SensorConfig(**sim_data.get("sensor", {}))
    sim_data["risk"] = RiskConfig(**sim_data.get("risk", {}))
    sim_data["clock_offsets_ms"] = tuple(sim_data.get("clock_offsets_ms", [0]))
    sim = Simulation(SimConfig(**sim_data))
    sim._keep_log = False  # live view never needs history
    steps = int(round(sim.cfg.duration_s / sim.cfg.dt))

    def frames() -> Iterator[dict]:
        for i in range(steps):
            sim.step(i * sim.cfg.dt)
            yield sim.last_frame

    return _view(frames(), sim.world.free, sim.world.grid.shape, sim.cfg.cell_size,
                 cell_size_px, fps, max_frames, screenshot, steps, loop=False)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("source", help="run log (.jsonl), or a YAML config with --live")
    parser.add_argument("--live", action="store_true", help="simulate the YAML config live")
    parser.add_argument("--cell-size-px", type=int, default=24)
    parser.add_argument("--fps", type=int, default=None)
    parser.add_argument("--max-frames", type=int, default=None)
    parser.add_argument("--screenshot", default=None, help="save the last frame as PNG")
    args = parser.parse_args()
    if args.live:
        live(args.source, args.cell_size_px, args.fps or 30, args.max_frames, args.screenshot)
    else:
        replay(args.source, args.cell_size_px, args.fps or 10, args.max_frames, args.screenshot)


if __name__ == "__main__":
    main()
