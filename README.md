# Autonomous Maze-Solving Robot (Robotex 2025)
 
Navigation software for a robot that explores and solves a maze it has never seen. Our team won **first place at Robotex Azerbaijan and Robotex Turkey in 2025**.
 
## The task
 
The robot has to reach the center of an unknown maze. Because it has no map at the start, it must first explore the maze and build one, then use that map to find the shortest route to the goal.
 
## How it works
 
I designed and coded the navigation software in two stages.
 
### 1. Exploration: depth-first search
 
- The robot uses **depth-first search with an explicit stack**.
- It follows one corridor to the end, recording the walls its **distance sensors** detect at each cell.
- At a dead end, it drives back to the last point where it turned and tries the next unexplored path.
 
### 2. Shortest path: A*
 
- Once the map is complete, **A\* with a Manhattan-distance heuristic** finds the shortest route from the start to the center.
 
## Hardware and constraints
 
- **Controller:** ESP32 microcontroller
- **Language:** MicroPython
- **Sensors:** distance sensors for wall detection
 
Two limits shaped the design:
 
1. **Wall detection relied on simple distance thresholds**, which were not always reliable.
2. **Everything had to run on a small onboard controller**, with very limited memory and processing power.
 
Working within these limits taught me to design for the hardware, not against it.
 
## Repository contents
 
| File | Description |
|---|---|
| `main.py` | Main program: exploration, mapping and path planning |
| `main9cm.py`, `main18cm.py` | Variants of the main program (9 cm and 18 cm versions) |
| `MotorControl.py` | Motor control |
 
<!-- Check the descriptions above and adjust them if needed. A photo or short video of the robot would make this README much stronger. -->
 
## Author
 
Yusif Novruzlu, with the Robotex 2025 team
