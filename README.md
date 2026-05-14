# Dynamic Obstacle Avoidance using Cost Field Matrix (KUKA iiwa7)

## 📌 Overview

This project implements a **dynamic obstacle avoidance framework** for the KUKA iiwa7 robotic arm using:

* Dijkstra’s Algorithm
* Gaussian Cost Field Modeling
* Inverse Kinematics (IK)
* MATLAB Robotics Toolbox

The robot continuously replans its path in real-time to avoid moving obstacles.

---

## 🧠 Key Features

* Dynamic cost field generation
* Real-time path replanning
* Moving obstacle simulation
* Heatmap visualization of cost fields
* Export of all iterations into a single PDF

---

## 📁 Project Structure

```
src/        → MATLAB simulation code
docs/       → Research paper
results/    → Generated outputs
```

---

## ▶️ How to Run

1. Open MATLAB
2. Navigate to `src/`
3. Run:

```matlab
dynamic_obstacle_avoidance
```

4. Enter target coordinates when prompted

---

## 📊 Output

* Robot animation with obstacle avoidance
* Final trajectory visualization
* Cost field heatmaps
* PDF export of all iterations

---

## 🧪 Technologies Used

* MATLAB Robotics Toolbox
* KUKA iiwa7 model
* Dijkstra Path Planning
* Gaussian Cost Mapping

---

## 📄 Research Paper

Available in `docs/paper.docx`

---

## 🚀 Future Improvements

* 3D cost field extension
* Sensor-based real-time input
* ROS2 integration
* Reinforcement learning-based planning

---

## 👨‍💻 Authors

* Gajula Sai Siddhartha
* RV Neeraj
* A. Lohith
* Praddep

---
