# FPGA Maze Solver

A maze solver in Verilog. You draw a maze with three buttons, the hardware finds the shortest path with a breadth-first search (Lee's algorithm), and the result is drawn on a 640 × 480 display.

**[Try the browser simulator](https://maze-solver-steel.vercel.app)**. It is a JavaScript version of the same state machine, so no FPGA is needed.

![Drawing a 12 by 12 maze in the browser simulator and solving it](docs/simulator.gif)

**Status:** both testbenches pass in Icarus Verilog. The design has run on a Xiaomeige ACG525 board (Gowin GW5A-25A), but there are no photos of that run, and the board top level used for it is not in this repository. `top_hdmi.v` is a rewrite that has **only been simulated, not tested on the board**.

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

<img src="docs/architecture.png" width="420" alt="Block diagram: buttons, debounce, controller, maze editor and memory, breadth-first search, path reconstruction, VGA output">

The "done" signals that return from the editor, the search and the path module to `fsm_controller` are left out. For the board, `top_hdmi.v` wraps this design and adds the clock PLL, the reset and `hdmi_out`.

## Modules

| File | Role |
|---|---|
| `top_hdmi.v` | Board top level: PLL, reset, button polarity, HDMI output |
| `top_module.v` | Connects the maze modules below, with VGA output |
| `fsm_controller.v` | 13-state controller for setup, editing, solving and display |
| `lee_pathfinder.v` | Breadth-first search with a 256-entry queue and a distance map |
| `path_reconstructor.v` | Traces the shortest path back from the target |
| `maze_memory.v`, `maze_editor.v` | 16 × 16 cell storage and the cell-by-cell editor |
| `vga_controller.v` | 640 × 480 timing and drawing |
| `hdmi_out.v`, `tmds_encoder.v` | HDMI output for the Gowin board |
| `button_debounce.v`, `value_selector.v`, `clock_divider.v` | Button and value input, blink clock |
| `fap_final.cst` | Pin locations for `top_hdmi.v` on the ACG525 |
| `tb_top_module.v` | Testbench for the solver |
| `sim/` | Testbench for the HDMI build, and simulation models of the Gowin parts |
| `index.html` | Browser simulator |

## Run the testbenches

You need [Icarus Verilog](https://steveicarus.github.io/iverilog/). Use `-g2005`, because the signal name `dist` is a reserved word in SystemVerilog.

```bash
git clone https://github.com/tien2805/Maze_Solver.git
cd Maze_Solver

# Solver: enters a 4 x 4 maze and solves it
iverilog -g2005 -s tb_top_module -o maze.vvp *.v
vvp -n maze.vvp

# HDMI build: takes a few minutes
iverilog -g2005 -s tb_top_hdmi -o hdmi.vvp *.v sim/*.v
vvp -n hdmi.vvp
```

The first should end with `TEST PASSED: Shortest path found!` and the second with `TEST PASSED: 4 HDMI frames checked`.

The HDMI testbench presses the keys as the board does, solves a 3 × 5 maze, then decodes the picture from the HDMI pins alone and checks the timing and every pixel. This is the picture it recovers:

<img src="docs/hdmi-simulation.png" width="420" alt="Frame decoded from the simulated HDMI pins: a 3 by 5 maze with a blue start, a red target and a green path">

## Build for the ACG525

1. In Gowin EDA, create a project for `GW5A-LV25UG324C2/I1`.
2. Add the `.v` files from the repository root except `tb_top_module.v`, and add `fap_final.cst`. Do not add the `sim/` folder.
3. In the IP Core Generator, create a PLL named `Gowin_PLL` with a 50 MHz input, `clkout0` = 125 MHz and `clkout1` = 25 MHz, both with phase 0, and enable the `lock` and `reset` ports. Add every file it generates. If the generated module has no `mdclk` input (older Gowin EDA versions), delete the `.mdclk` line in `top_hdmi.v`.
4. In Place & Route > Configuration > Dual-Purpose Pin, tick "Use SSPI as regular IO" and "Use CPU as regular IO". One HDMI pin (R5) is shared with these functions, so the build fails without this.
5. Set `top_hdmi` as the top module, then run synthesis and place and route.

The keys on this board read 0 while pressed, so `top_hdmi.v` inverts them. Set `KEY_ACTIVE_LOW` to 0 for active-high buttons.

## Limitations

- `top_hdmi.v` has not been tested on the board. The simulation uses simplified models of the PLL and the output serializers.
- **Only the first maze after power-up is solved correctly.** The "done" flags of the editor, the search and the path module stay set from the previous run, so from the second maze on, the editor is skipped or the path is wrong. Power-cycle the board between mazes.
- Use 1 to 15 rows and columns. The buttons also allow 0 and 16, but both are stored as 0 and do not work.
- The testbenches cover one maze each. Larger grids and the "no path" case have no automated test.
- The browser simulator reproduces the behaviour, not the clock-level timing.
