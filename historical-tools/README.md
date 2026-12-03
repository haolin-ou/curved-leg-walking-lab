# Archived construction and diagnostic tools

This folder preserves 19 Python files and seven historical output/metadata files (26 records; 54,244 prepared bytes) recovered from the later walking project. It records how the model, viewer, diagnostics and Blender replay were assembled. Source and prepared hashes and path cleanups are in `manifest.json`. These files are distinct from the current runnable repository entry points.

The top-level historical files cover Blender model construction/export, MuJoCo scene construction, replay preparation and video rendering. `artifacts/diagnostic_sources/` preserves Jacobian/stance probes, slow/stiff parameter experiments and intermediate source-patching scripts. Some patchers read and rewrite sibling source files by string replacement. They are historical construction evidence, not an installation procedure or a new validated feature.

These scripts retain assumptions about their original directory layout, sibling `curved_sim` / `blender_concept` sources, Blender scenes, encoder executable and intermediate datasets. Packaging under `historical-tools/` does not satisfy those dependencies. Private project prefixes were removed where present; path-cleaned files are not drop-in runtime replacements. Do not claim that these tools were executed successfully from the publication layout.

Run `python audit.py` with standard-library Python 3.11 to check all prepared hashes and parse the 19 Python sources without importing them. This audit passed during recovery. Original recorded simulations, current offline/runtime validation and historical errors remain separately described in the repository README and `evidence/full-historical-traces/`. No expensive render, new training, hardware test or source patcher was executed for this recovery.

The model's inherited geometry and engineering assumptions retain the attribution and limitations of the parent repository. Estimated masses, configured actuator limits and replay poses are not measured hardware specifications. Source restoration does not resolve the earlier rank deficiency or folding/rolling failures, nor make the visual replay a new physics experiment.
