<img width="1700" height="1078" alt="image" src="https://github.com/user-attachments/assets/98792584-ded6-4987-9edc-d927d9e942c1" />

# Battle-of-Bots
code and description of Battle bot from our Akiba team
# Akiba Bot — 1.5 kg Combat Robot

Open engineering repository for **Akiba Bot**, a 1.5 kg combat robot built by **Team Akiba** (**Akiba-lab**). Designed around rapid iterative prototyping, 3D-printed chassis components, and responsive radio control for competitive arena bouts.

---

## Overview

Akiba Bot pairs a compact, weight-conscious 1.5 kg frame with an active vertical spinner weapon and a servo-actuated striking spike. The build focuses on quick part replacement between matches, straightforward field maintenance, and reliable control latency.

### Key Hardware Specs
* **Weight Class:** 1.5 kg
* **Chassis & Structural Parts:** 3D-printed PETG
* **Primary Weapon:** 3115 900KV brushless motor driving a vertical spinner
* **Secondary / Active Mechanism:** Servo-actuated striking spike
* **Drive System:** Brushed drive motors
* **Radio Link:** BETAFPV ELRS Lite receiver paired with a RadioMaster T8L transmitter

---

## Repository Structure

> Adjust folder paths below to match your local branch or workspace layout.

```text
battle-bot/
├── cad/                  # Parametric CAD assemblies & drawings (e.g., Autodesk Fusion 360)
├── stl_3dprint/          # Print-ready meshes & slicer profiles (PETG)
├── firmware/             # Receiver/controller configs, motor mixing & test sketches
├── electronics/          # Wiring diagrams, pinouts & power/RF notes
├── docs/                 # Weight logs, match prep checklists & spare part notes
└── README.md
