Overleaf project: final report (ROB8501, Group 1)
MRAS: Certified Collaborative Motion for Multi-Robot-Assisted Surgery via Symbolic Control and Runtime Safety

Upload this zip in Overleaf: New Project > Upload Project. Main file: main.tex. Compiler: pdfLaTeX.

Files
  main.tex    the paper (IEEEtran conference class, which Overleaf provides)
  refs.bib    the references (BibTeX, IEEEtran style)
  fig/        the seven figures

To fill in before submitting
  - Table IV (baseline planners in simulation) is empty on purpose. When the benchmark runs of T1, T2, T3 and T4
    are in, fill the "Finished" and "Time" cells and rewrite the places that say the comparison is pending:
    the caption of Table IV, "Baselines" in Section VI, "Against other planners (sim)" in Section VII-F, the last
    sentence of "What the results support", the "Evidence" item of the Limitations, and the last sentence of the
    Conclusion.
  - main.tex, lines 21-22: \codeversion (commit hash or tag of the submitted code) and \videourl (video link).
    Both print in bold brackets in the PDF until they are filled in.
  - Section "Individual contributions": each member confirms the line that names them.
  - Section "Code, data and demonstration": check the video paragraph (what the operator does) and the
    checklist paths against the submitted version of the repository.
  - refs.bib: confirm that laha2024 is the PMAF method used in nova2_bench.
  - Acknowledgement of AI assistance: keep or remove according to the course policy.

What the paper covers
  - One set-up: the 49 x 35 mm sponge on the load-cell plate under the camera.
  - Four tasks: T1 swap, T2 probe, T3 dissect, T4 supported cut.
  - Table III is the final real run of each task. scripts/run_table.py in the repository prints it from the logs.
  - Figures 1 and 4 to 7 come from those runs (docs/final_report/make_figures.py in the repository). Figure 2 shows
    the four tasks in the simulator on the final scene; Figure 3 is a drawing.
  - Ablations A, B and D and the comparison with the fixed-leader planner keep the numbers of the earlier
    arrangement of the setup (larger sponge on the table); the text says so wherever they appear. The injected faults of
    ablation A are timed to that arrangement and would have to be re-timed before the test is repeated on the final scene.
  - No experiment dates or clock times anywhere; runs are named by task.
