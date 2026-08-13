# 🔴 Red CEM 1.0 — Deterministic Nozzle Generator (C# / PicoGK)

**Red CEM 1.0** is the foundational prototype of **Project Red** (**Synworx / Red Research Private Limited**). Built using **C#** and powered by LEAP 71’s open-source **PicoGK** implicit geometry engine, Red CEM 1.0 implements exact mathematical algorithms to programmatically generate 3D volumetric CAD models for liquid rocket engine nozzles using **Rao's Parabolic Approximation Bell Nozzle** profile.

---

## 🏛️ Project Philosophy & Scope

- **Deterministic Engineering**: Employs classical thermodynamic equations and geometric formulas to calculate exact nozzle contours without probabilistic approximations or neural networks.
- **Implicit Voxel Modeling**: Leverages **PicoGK**'s voxel/SDF (Signed Distance Function) engine to construct watertight 3D geometries, avoiding surface mesh breakdown common in traditional B-Rep CAD kernels.
- **Sovereign Local Execution**: Executes entirely locally in C# on sovereign hardware, protecting proprietary engineering logic from cloud-based dependencies.

---

## 🚀 Key Features

* **Rao's Bell Nozzle Profile Engine**: Programmatically computes converging-diverging contours based on Rao’s parabolic method for ideal rocket expansion.
* **Implicit Geometry Voxels**: Direct generation of voxel fields via PicoGK, enabling zero-error boolean operations and solid wall generation.
* **3D STL / Mesh Export**: Exports fully watertight, 3D-printable geometry formats directly from voxel fields.
* **Input Parameter Validation**: Calculates required throat area ($A_t$), expansion ratio ($\epsilon$), and axial length constraints deterministically before generating geometry.

---

## 💻 Technical Stack & Prerequisites

* **Language**: C# / .NET (6.0 or higher)
* **3D Geometry Engine**: [PicoGK](https://github.com/LEAP71/PicoGK) (Compact geometry kernel for implicit modeling)

---

## Licensing

### Code License
- **Red CEM 1.0**: Licensed under AGPL-3.0.
- **Future Versions (Red CEM 2+)**: Will be proprietary and licensed separately

### Brand Protection
- **"RED"™** is a trademark of Red Research Private Limited
- Commercial use of these names requires explicit written permission
- See [NOTICE](NOTICE.txt) file for detailed trademark information
