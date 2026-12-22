# FPGA Maze Solver

A maze solver in Verilog. You draw a maze with three buttons, the hardware finds the shortest path with a breadth-first search (Lee's algorithm), and the result is drawn on a 640 × 480 display.

**[Try the browser simulator](https://maze-solver-steel.vercel.app)**. It is a JavaScript version of the same state machine, so no FPGA is needed.

![Drawing a 12 by 12 maze in the browser simulator and solving it](docs/simulator.gif)

**Status:** the testbench passes in Icarus Verilog, and the design has run on a Xiaomeige ACG525 board (Gowin GW5A-25A). There are no photos of the board run.

## How it works

1. Set the number of rows and columns.
2. Mark each cell as open or wall.
3. Set the start and target cells.
4. The search spreads out from the start and stores each cell's distance.
5. When it reaches the target, a second state machine walks the distances back to the start and marks the path.
6. The display shows the path, or reports that there is none.

| Button | Browser key | Action |
|---|---|---|
| `SW0` | `A` | Decrease the value, or mark the cell as open |
| `SW1` | `D` | Increase the value, or mark the cell as a wall |
| `SW2` | `Enter` | Confirm and continue |

## Architecture

```mermaid
flowchart TB
    btn([SW0, SW1, SW2]) --> db["button_debounce (x3)"]
    db --> fsm[fsm_controller]
    db --> vs[value_selector]
    db --> ed[maze_editor]
    vs -- value --> fsm
    fsm -- enable --> ed
    ed -- cells --> mem[(maze_memory)]
    fsm -- start --> bfs[lee_pathfinder]
    mem --> bfs
    bfs -- distances --> rec[path_reconstructor]
    fsm -- start --> rec
    mem --> vga[vga_controller]
    rec -- path --> vga
    fsm -- state --> vga
    vga --> out([VGA out])
```

The "done" signals that return from the editor, the search and the path module to `fsm_controller` are left out. `hdmi_out` is not connected in `top_module.v` (see [Limitations](#limitations)).

## Modules

| File | Role |
|---|---|
| `top_module.v` | Connects the modules below, with VGA output |
| `fsm_controller.v` | 13-state controller for setup, editing, solving and display |
| `lee_pathfinder.v` | Breadth-first search with a 256-entry queue and a distance map |
| `path_reconstructor.v` | Traces the shortest path back from the target |
| `maze_memory.v`, `maze_editor.v` | 16 × 16 cell storage and the cell-by-cell editor |
| `vga_controller.v` | 640 × 480 timing and drawing |
| `hdmi_out.v`, `tmds_encoder.v` | HDMI output for the Gowin board |
| `button_debounce.v`, `value_selector.v`, `clock_divider.v` | Button and value input, blink clock |
| `tb_top_module.v` | Testbench |
| `index.html` | Browser simulator |

## Run the testbench

You need [Icarus Verilog](https://steveicarus.github.io/iverilog/).

```bash
git clone https://github.com/tien2805/Maze_Solver.git
cd Maze_Solver
iverilog -g2005 -s tb_top_module -o maze.vvp *.v
vvp -n maze.vvp
```

It enters a 4 × 4 maze through the buttons, solves it, and should end with `TEST PASSED: Shortest path found!`. Use `-g2005`, because the signal name `dist` is a reserved word in SystemVerilog.

## Limitations

- The testbench covers one 4 × 4 maze. Larger grids and the "no path" case have no automated test.
- The pin file `fap_final.cst` is for the HDMI build with a 50 MHz clock, while `top_module.v` has VGA outputs and expects 27 MHz. The board wrapper that connects the clock PLL and `hdmi_out.v` is not in this repository, so you need to add one before building for the ACG525.
- The browser simulator reproduces the behaviour, not the clock-level timing.
