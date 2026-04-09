# FPGA Maze Solver with Lee's Algorithm

## Overview
This project is a hardware-accelerated maze solver designed for the **Xiaomeige ACG525 (Gowin FPGA)** development board, written entirely in Verilog. It employs a Finite State Machine (FSM) to handle user inputs for configuring a given maze (up to 16x16), finding the shortest path using **Lee's Algorithm (Breadth-First Search)**, and visualizing the entire process and final path via a **VGA Display output**.

Additionally, this repository includes a **Web Simulator Digital Twin** (`index.html`) that emulates the exact behavior, UI, and logic flow of the FPGA in a standalone web browser environment.

## Features
- **Configurable Dimensions:** Support for arbitrary maze sizes up to a 16x16 grid.
- **Interactive Maze Editor:** Input walls and paths manually cell-by-cell using the onboard tactical switches.
- **Custom Endpoints:** Define the `Start` and `Target` coordinates dynamically before execution.
- **Hardware Acceleration:** Heavily parallelized implementation of Lee's Algorithm (BFS) for near-instantaneous path exploration.
- **Path Reconstruction:** Hardware backtrack logic traversing distance gradients to compile the exact shortest routed path.
- **VGA Output:** Direct visual feedback rendering the maze structure, cursor position, endpoints, and the solved routing.
- **Digital Twin Simulator:** Test out the solver pipeline logic virtually before flashing bitstreams mapping via HTML/JS.

## Project Architecture
- `top_module.v`: Top-level integration file tying together debouncers, FSM, memory, pathfinder, and VGA module.
- `fsm_controller.v`: Core 13-state Finite State Machine governing the setup, edit, execution, and display lifecycle.
- `lee_pathfinder.v`: The hardware algorithmic core running the Breadth-First Search expansion logic.
- `path_reconstructor.v`: Backtraces the BFS distance map from the target to the start point to resolve the final path.
- `maze_memory.v`: Handles the storage of the 16x16 coordinate grid and status flags.
- `maze_editor.v`: Manager logic for toggling states (wall vs. open space) during the editing phase.
- `vga_controller.v`: Drives horizontal/vertical sync and RGB channels mapping RAM data to screen pixels.
- `value_selector.v`: Modular component for adjusting numerical inputs (sizes, coordinate points).
- `button_debounce.v`: Ensures clean signal transitions from the physical switches `SW0`, `SW1`, and `SW2`.
- `fap_final.cst`: The hardware pin constraints file specifically targeting the ACG525 Gowin FPGA.
- `index.html`: A graphical web simulator showcasing the state logic.

## Usage & State Flow
The FPGA uses three tactical switches for navigation and configuration:
- **`SW0`**: Decrement value / Set cell to Open Space
- **`SW1`**: Increment value / Set cell to Wall
- **`SW2`**: Confirm value / Next step

### Execution Sequence
1. **Idle**: Awaiting user start signal (Press `SW2`).
2. **Dimension Setup**: Input the `Rows` and `Columns` for the grid map using `SW0`/`SW1`.
3. **Maze Editor**: Visually edit the maze layout. For each cell, use `SW0` (Open) or `SW1` (Wall), followed by `SW2` to move to the next coordinate.
4. **Coordinate Mapping**: Select the `Start Row`, `Start Column`, `Target Row`, and `Target Column`.
5. **Pathfinding & Reco...**: The FPGA initiates the hardware BFS algorithms silently.
6. **Results Display**: The VGA outputs the shortest computed path in real-time, or signals a failure if no path exists. Press `SW2` to reset safely.

## Simulator Usage
If you do not have an FPGA available, simply open the `index.html` file in any modern internet browser. You can use the on-screen display software buttons or keyboard keys (`A`/`D` to Increment/Decrement, `Enter` to Confirm) to run through the entire state machine logic precisely as it would operate via Verilog.

## Development Requirements
- **Hardware**: Xiaomeige ACG525 (Gowin FPGA) or adaptable constraints for alternatives.
- **Display**: Any standard VGA (or HDMI via TMDS implementations) compatible monitor.
- **Toolchain**: Gowin EDA for project synthesis, simulation, place and route, and bitstream generation.
