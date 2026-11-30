# Source, failure history and rights

The historical local project contains a Blender-generated curved-leg model and a dedicated MuJoCo controller. It is a separate mechanism from the upstream Microduck robot. The source README says the appearance was interpreted from a single user-provided cream/lavender concept reference; unseen rear/internal structure and hinge arrangements were local modelling decisions, not an exact reconstruction. The reference's author/license is not established, so no reference image or blanket license to its appearance is included. Public portfolio presentation does not grant unrestricted reuse of the design.

The local implementation was developed with AI assistance. Contributions evidenced by source are the five-axis leg structure, bounded position-servo controller, kinematic planning in a separate MjData, geometry export and validation logic. A historical README alone does not establish sole human authorship or hardware performance.

External software used, not vendored: [MuJoCo](https://github.com/google-deepmind/mujoco), [NumPy](https://numpy.org/), [Pillow](https://python-pillow.github.io/), and originally [Blender](https://www.blender.org/). Retain those projects' own licenses. No upstream ONNX checkpoint, BAM implementation, proprietary motor CAD or hardware dataset is shipped in this batch. No repository-wide relicensing of uncertain visual material is asserted.

Preserved failure evidence: `evidence/historical/baseline_diagnosis.json` records rank-2 foot translation and only 2.5–2.7 mm foot-height variation in the earlier mechanism. The original `artifacts/last-error.txt` records `mujoco.FatalError: Could not allocate memory` while constructing planning MjData. That traceback contained a local home path, so only the error and context are summarized here. Its historical cause is not proven by the saved traceback. The current structural tests and simulation reports are distinct from that old failure.

The full Blender editing/rebuild pipeline is not part of this minimal runtime release: the existing .blend was recovered separately and regeneration depends on neighbouring modelling scripts. The exported scene, meshes and frame metadata included here support physics reproduction without claiming a complete CAD manufacturing workflow.

Media files are pre-existing simulation outputs; no new recording or real-robot footage is claimed. The original hardware duck footage on another computer is unrelated to this prototype and is deliberately not substituted.
