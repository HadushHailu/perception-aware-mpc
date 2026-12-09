# IEEE manuscript: independent multitask evaluation

`main.tex` is the editable master. `main.pdf` is the compiled nine-page full technical draft in standard IEEEtran conference format. Author names, affiliations and contact details remain pending at the author's request. This is not yet fitted to a selected venue's page limit or anonymization rules.

## Current evidence

The main study is the frozen 480-episode, 30-paired-block evaluation in `outputs/covariance_multitask_evaluation_v1`. The primary/aggregate application analysis is in `results/covariance_multitask_evaluation_analysis_v1`. Numerical tables were generated from its analysis.json. All archive hashes verified and five focused inference tests passed. No new simulations or optimizations were performed for this revision.

The paper includes the adaptation and posterior-consistency analysis, directional chance margins and local KKT sensitivity, three task definitions, frozen statistical protocol, adjusted primary intervals, secondary success intervals, complete failure taxonomy, conservatism, nominal failures, causal limitations, and the absence of an external comparator. It makes no hardware, exact-calibration, or collision-probability guarantee.

The four main figures show task geometry, combined-fault payload trajectories, calibration reliability, and paired placement errors. The effect-interval plot is supplementary because its values are retained in the primary and success tables. The full 480-episode atlas is also supplementary. The nine-page version preserves all 17 equations, all four tables, and all 16 references, with unchanged IEEE typography and margins. Earlier source is preserved in build/before_nine_page_revision/.

Raw phasewise diagnostics, per-independent-case exposure analysis and a new covariance-only attribution analysis are not represented as completed. Existing development exposure/mechanism checks are described separately. The present manuscript limits its conclusions accordingly.

## Compile and edit

Use `bash paper/build.sh` from the repository root, or `bash build.sh` inside this directory. The portable ZIP can be uploaded to Overleaf with main.tex as the main document and pdfLaTeX as compiler. Bibliography entries are inlined in main.tex; references.bib and update_bibliography.py remain available for bibliography maintenance.

The built-in editor was requested for main.tex. Its compiler could not obtain the required Tectonic bundle; the existing local pdfLaTeX compiled successfully. The final PDF has no undefined references, LaTeX warnings or overfull boxes, and all nine pages were visually inspected. Ordinary underfull-box notices remain.

## Template provenance

IEEEtran v1.8b came from the CTAN Illinois mirror, https://ctan.math.illinois.edu/macros/latex/contrib/IEEEtran.zip . The original distribution and notices remain in template/. Its archive SHA256 is e0cd4f5afbd42c8076092280e72b3e0a5111efe501d35de9f715cfb8da313cb4. The local class is unchanged.

## Submission preparation

Supply author details, select the venue, adapt the page count and review format, and obtain coauthor approval. The contextual literature is not an implemented external robot benchmark. Raw local archives are not claimed to be publicly released. Those limitations cannot be removed by editing the wording.

## All-task trajectory figures

`trajectory_atlas.pdf` contains the all-480 overview followed by larger passage, precision and stacking figures with placement zooms. Full PDF/PNG/SVG versions and all native trajectory arrays are in `results/covariance_multitask_trajectories_v1/`. All 76 failures and eight early stops are retained. The plots show executed world-XY paths, not MPC predictions. No new simulation or optimization was run.

## Publication figure reproduction

Run `MPLCONFIGDIR=/tmp/mpc-publication-mpl python3 paper/make_publication_figures.py` from the repository root. Inputs are the frozen report, existing analysis and cached trajectory arrays; this performs no simulation or controller solve. PDF/PNG/SVG outputs and numerical coverage intervals are in `results/publication_figures_v1/`. Coverage bands are pointwise descriptive 95% intervals from resampling whole paired seed blocks, not simultaneous bands or additional primary tests. Placement plots use a labeled symmetric-log scale and distinguish early-stop distances. The source ZIP compiles independently; regenerating figures requires the repository data named by the script.
