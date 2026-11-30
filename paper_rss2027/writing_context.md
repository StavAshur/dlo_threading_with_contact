# RSS 2027 Extended Abstract: writing-session context

Working notes for improving the writing of the Stage-1 extended abstract
(`main.tex` + `sections/*.tex`). Not part of the paper. Created 2026-11-27.

---

## 1. Ground rules for this session (from Stav)

1. **Be critical.** No softening. Say plainly when something is weak, wrong, unclear, or unnecessary.
2. **When asked to criticize or improve:** propose big changes whenever there is a rational reason
   (correctness, clarity, flow, structure, reviewer impact, ...), **and always also** give a version
   close to the original with only small changes.
3. **When asked for small changes only:** give only small changes, unless a big change is very
   important (then say why, briefly, and keep it separate).
4. **LLM reviewers matter.** Assume many reviewers use LLMs (summarizing, checking claims,
   assessing novelty and hypotheses, drafting review text, checking references). Whenever a
   suggestion is motivated, even partly, by LLM-assisted review, mark it with the flag below.

### LLM flag convention (use every time)

> 🤖 **LLM-REVIEW REASON:** <why this change helps with LLM-assisted reviewing>

Put it as its own blockquote line right under the suggestion it belongs to, so it cannot be missed.

---

## 2. RSS 2027 Stage 1 requirements (checked 2026-11-27)

Sources: roboticsconference.org/information/cfp/, /information/reviewer-guidelines/,
/information/author-faq/ (the un-hyphenated URLs 404).

**Deadline:** Dec 4, 2026, 11:59pm AoE, OpenReview. Submissions can be replaced until the deadline.
Stage 1 decision Feb 5, 2027; rebuttal Feb 5-12; Stage 2 decision Feb 26; final paper Apr 16.

**Length and format**
- Max 6 pages: up to 5 pages of content + 1 page of references. Appendices count toward the 5.
- Do not modify the template (font size, page size, spacing) -> may be desk-rejected.
- No page numbers, no "Draft"/"To appear", PDF only, Type-1 fonts.
- Nothing beyond the 5+1 pages is reviewed (no websites, no supplementary material in Stage 1).
  Links are strongly discouraged, even anonymous ones.

**Anonymity (desk-reject risk)**
- No names/affiliations, no acknowledgments, anonymized PDF metadata, no lab logos in photos.
- Self-citations in the third person ("In previous work [x] ..."), treated like any other work.

**References:** "hallucinated" citations -> desk rejection; automated checks are run.
Reviewers are told to flag hallucinated references and any CFP rule violation.

**What Stage 1 must contain**
- "a semi-complete paper; while the problem statement, hypotheses, and methodology must be fully
  fleshed out, it is expected that experiments or empirical validations will be missing or
  preliminary."
- "The core of the manuscript must lay out the proposed methods, detailing the insights to be
  gained (even in the event of negative results)."
- Related work: "cite only literature directly tied to the paper's central problem and novelty";
  judged on direct relevance, not comprehensiveness.
- FAQ #9: not a position paper; needs "a concrete technical problem formulation, a rigorously
  defined proposed methodology, clear testable hypotheses, and the specific scientific insights to
  be gained."
- FAQ #1: hypotheses may be purely empirical. Their example: "tactile feedback reduces insertion
  failures under pose uncertainty of ±5 mm" (note: quantitative and falsifiable).
- FAQ #2: a negative result needs rigorous methodology (e.g., ablations), candidate explanations,
  and experiments designed to discriminate between them.
- FAQ #8: the process moves away from "beat the baseline" gatekeeping toward hypothesis-driven
  science; Stage 1 asks "Are the problem, hypotheses, and proposed methodology rigorous and
  insightful?"

**Reviewer form (Stage 1) — write to these fields**
| Field | Scale | What the reviewer judges |
|---|---|---|
| Value of Hypothesis | 1 Limited Interest, 2 Possibly Interesting (unclear / not sufficiently motivated), 3 Interesting (limited subfield), 4 Strongly Interesting | relevance and impact of the hypothesis; reviewers may propose "concrete variations on the hypothesis statement" |
| Feasibility of Conclusion | 1 Weak, 2 Limited (only part can be supported), 3 Good, 4 Very Strong | can the planned evaluation support **or falsify** the hypothesis; is there "a clear plan on how this will be executed and interpreted into a conclusion" |
| Extension Charter | list | what the reviewer wants done for Stage 2 |
| Confidential comments | text | anonymity, plagiarism, formatting |

"Negative results are valued equally with positive ones."

**LLM policy:** LLM use is permitted for authors and reviewers; disclosure encouraged, not
mandatory. Authors are fully responsible for all text. (No explicit rule found on hidden text /
prompt injection, but see Sec. 3: never do it.)

---

## 3. Writing for LLM-assisted review

Compiled from a literature search on 2026-11-27. These sources are **for our guidance only — do
not cite any of them in the paper without checking them first** (several are preprints, and I have
not verified each one).

**How reviewers use LLMs** (ICML 2026 reviewer survey, arXiv:2609.19420, as reported):
- 66.5% to understand the paper
- 37.5% for related work
- 40.7% to check correctness
- 16.2% to draft review text

### What the studies report
- **Front matter dominates.** LLM ratings from the title, abstract and intro alone reach more than
  95% of the full-paper rating (Ye et al. 2024, arXiv:2412.01708).
- **They repeat the limitations authors state.** LLM reviews matched author-disclosed limitations
  about 4.5× more often than human reviews did (Ye et al.).
- **They underweight novelty and over-ask for experiments.** GPT-4 commented on novelty about 10×
  less often than humans and asked for more datasets about 2× more often (Liang et al., NEJM AI
  2024). See also Shin et al., EMNLP 2025.
- **They are lenient and their scores cluster around 6–7 out of 10.** Weak papers gain the most
  (Zhu et al. 2025; Sharma, Joachims & Dean 2026).
- **They are poor at finding errors** (≤21% recall on the SPOT benchmark) and **accept fabricated
  strengths** (MMReview).
- **Cautious rewording of claims cost about 0.4 out of 10; bold rewording cost nothing.** This
  comes from one small study (Wang et al. 2026). Treat it as weak evidence.
- **Their summaries overgeneralize findings** about 5× more often than humans do (Peters &
  Chin-Yee 2025).
- **They read figures and charts badly.** On CharXiv, GPT-4o scored 47% against 80% for humans.
  Some pipelines send only the extracted text plus captions, and math and lists extract badly.

### Rules we apply (evidence grade in brackets)
1. **The title, abstract and intro must carry the whole argument:** problem, numbered hypotheses,
   method, preliminary result or expected insight, and contributions with their scope. [strong]
2. **State novelty as an explicit contrast:** "Unlike [n], which assumes X, we Y." Name the
   closest prior work in the intro, and end each related-work paragraph with the difference from
   ours. [moderate]
3. **Make hypotheses testable and labeled.** Each gets a metric, a comparison condition and a
   predicted direction or threshold, labeled H1/H2/H3 and referenced by label everywhere. Use the
   form's words: "support or falsify", "insight even if negative". [moderate]
4. **Put the scope inside the claim sentence** ("planar, one Nitinol rod, N trials") so that
   summaries cannot overgeneralize. [moderate]
5. **Write claims precisely and confidently, without stacked hedges.** Keep uncertainty in specific
   limitation sentences. [speculative to moderate]
6. **Write a specific limitations paragraph** that says why each limitation does not undermine the
   hypothesis test, or how Stage 2 handles it. LLMs will repeat its framing. [moderate]
7. **Put every key number and takeaway in the text and the captions,** never only inside a figure.
   Captions should be self-contained and state the takeaway. [moderate]
8. **Define each symbol in words near its first use, and explain key equations in prose.**
   [moderate]
9. **Pre-empt requests for more baselines or datasets:** justify the chosen baselines, ablations and
   conditions explicitly. [moderate]
10. **Use one term per concept** (Sec. 5). [speculative]
11. **Check every reference against its DOI or arXiv ID; never take references from LLM memory.**
    [strong, because the policy requires it]
12. **Keep strict anonymity, with self-citations in the third person.** [strong, because the policy
    requires it]
13. **Before submitting, check the PDF's text layer.** Add `\input{glyphtounicode}\pdfgentounicode=1`
    (this does not change the layout), run `pdftotext`, then ask 2–3 LLMs to summarize the paper
    and list its hypotheses, claims with their evidence, and novelty versus the cited work. Fix
    whatever they misread. [speculative but cheap]

### Never do
- **Never add hidden or invisible text, or prompts aimed at LLMs** (white text, tiny fonts,
  metadata). ICML 2025 called this scientific misconduct, and ICML 2026 desk-rejects all of the
  authors' submissions for it. Conferences now plant their own detectors. RSS makes authors
  "completely responsible for any text".
- **Don't overclaim because LLMs reward boldness.** Humans and area chairs decide, and the effect is
  small.
- **Don't pad.** The page cap prevents it, and padding dilutes the front matter.
- **Don't put essential content only in figures.**
- **Don't treat "an LLM review found no problems" as validation.**

---

## 4. Paper scope (what is in / out)

### AUTHORITATIVE SCOPE (from Stav, 2026-11-27) — this overrides everything below it
- **Core contribution:** control and motion-planning primitives for a grasped Nitinol rod that is in
  contact with an **edge of a polyhedral obstacle**. The primitives:
  1. move the end effector along the edge, sliding the contact point along the edge;
  2. move the end effector forward or backward, advancing or retracting the tip along its current
     direction;
  3. a few rotations of the end effector, each about a different axis, with a different effect on
     the tip pose.
- **Hypotheses: none yet. Stav writes them alone. Do NOT propose hypotheses or hypothesis-like
  "expected insights."** Leave placeholders and come back to them later.
- **Planned experiment:**
  - A stationary pole is fixed vertically to a surface in front of the robot.
  - A cardboard board with a drawn grid is placed so that tip poses that hit ("stab") the grid
    cells require contact between the Nitinol rod and the pole.
  - The robot tries to stab target grid cells with the rod it grasps.
  - This is the setup drawn in `figures/board_env.pdf`.
- **No external sensing ring** (no sensorized edge, no measured contact location).
- **Sensing (2026-11-29):** wrist F/T and/or tactile sensors on the gripper; may compare them or combine them.
- **Planned components:**
  - a learned model that predicts the tip state from F/T + proprioception;
  - the primitives;
  - an RL policy that uses the primitives;
  - an ablation with vs. without the state estimate (maybe other comparisons).
- **No data yet.**
- **Writing order:** title and abstract first.
- **Consequence:** most of the current outlines are obsolete and will be rewritten later:
  - the H1–H3 and Rfree/Rcon outline;
  - the sensorized-edge subsection;
  - the contact input $\cpt$ and $\cang$;
  - the Jacobian servoing;
  - the input ablation involving contact location.

**Old draft (per `main.tex` and `sections/` before 2026-11-27, partly obsolete):** title "Elastic Rod Manipulation Using a Contact
Point". A robot grips one end of a naturally straight, superelastic Nitinol rod. The rod touches an
environment edge (a conductive-TPU ring that senses the angular contact location). The contact acts
as an "ad-hoc joint" that lets the tip reach poses unreachable without contact. Vision-free tip-pose
estimation from gripper pose + wrist F/T (Bota SenseONE) + contact location; camera (RealSense D435)
used only for ground truth. Hypotheses H1 reachability, H2 vision-free estimation (+ value of the
contact location), H3 closed-loop contact-aided steering. Planar (2D) first, then 3D.
Robot: Yaskawa Motoman SDA10F, one arm. ROS 1 Noetic + MoveIt.

**From `material/`, probably NOT in scope any more (confirm with Stav):**
- "Angular threading" through a known bent tunnel (`material/1_introduction.tex`, figure
  `angled_tunnel.pdf`) — survives only as motivation / an example of contact as a pivot.
- "DLO collision detection": find the unknown subset of obstacles touching the DLO and its curve
  γ(s) (two grippers, disk obstacle). Superseded by the single known contact on a sensorized edge.
- Two-arm / two-gripper settings.
- Calibration logistics (`day 1.txt`, `Day 2.txt`): hand-eye calibration, camera on the second arm.
  Only relevant as a ground-truth-accuracy detail in the setup.

**From `material/`, still relevant:**
- Work plan (`DLO_Research_Work_Plan_Overleaf.tex`): main research question = can the tip pose of a
  Nitinol rod be predicted from EE pose + F/T + contact point without vision; train and compare
  several neural models on held-out data; challenges = sensor noise, inaccurate contact info,
  synchronization, changing deformation. This is H2 almost verbatim.
- Related-work notes on lvw-crcrisb-24, zdpp-dhattfmn-19, wjly-cratmp-22, slk-ftmdloeffi-22,
  nkot-sditfw-97, kr-aecsagphi-22 (already merged into `sections/2_related_work.tex`).

---

## 5. Terminology (proposed canonical terms — confirm, then keep consistent everywhere)

| Use | Instead of / notes |
|---|---|
| elastic rod (the object studied); DLO only for the general class | mixing "DLO", "rod", "elastic rod" for the same object |
| tip, tip pose $\tpose$ | "end", "free end", "DLO's end" |
| gripper pose $\gpose$ | "end effector pose", "robot configuration" (different things) |
| wrist wrench $\wrench$ (from the F/T sensor) | "F/T readings", "haptic measurements" when only the wrench is meant |
| contact point: the point where the rod touches the edge. It moves along the edge (sliding primitive) and along the rod (advance/retract) | "contact location", "contact information" |
| edge (of the obstacle) | "environment edge", "object edge", "ring" (the ring is gone) |
| **pole** (the vertical obstacle in the experiment) — NEVER call it "rod" | "stationary rod": collides with the Nitinol rod; the reader cannot tell which rod is meant |
| motion primitives (edge-contact primitives) | mixing "control primitives", "planning primitives", "motion primitives" |
| F/T (wrist), tactile (on the gripper), proprioception; "haptic" = umbrella for F/T + tactile | using "tactile" for F/T readings (different sensors) |
| ad-hoc joint (pivot) | define once, then use one term |
| support / falsify a hypothesis | "prove or refute" (experiments do not prove) |

---

## 6. Open questions for Stav

1. Core scope: is the paper centered on vision-free tip-pose estimation (H2), with reachability and
   steering as motivation? Or must steering (H3) be a full hypothesis with a designed controller by
   Dec 4?
2. Preliminary data: is there a planar dataset or any numbers yet for Table II and the abstract?
3. Order of work: title and abstract first, or intro first?

_(record answers here)_

---

## 7. Issue log (running list from reviews of the text)

### First pass, 2026-11-27 (draft state: abstract + 3 intro paragraphs + 3 related-work paragraphs in prose; everything else is outline)

**Global / structural**
- G1. Only ~1.2 pages are prose, 7 days before the deadline. Stage 1 requires the problem
  statement, hypotheses and methodology to be "fully fleshed out"; all three are still outlines
  with TODOs (friction model, gravity, sensing principle, final model list, controller choice).
- G2. [RESOLVED 11-27 -> Sec. 4: primitives + estimator + RL] Scope is unsettled. The intro prose promises "a small number of motion primitives"; the
  outline promises Jacobian-based closed-loop servoing (H3); the work plan covers estimation only.
  The hypotheses, method and experiments cannot be written well until this is fixed.
- G3. [RESOLVED 11-27: ring dropped] Sensorized environment: contact location comes from a conductive ring *on the environment*.
  Reviewers (human and LLM) will ask how this transfers to the motivating applications (engine
  inspection etc.), where the environment cannot be instrumented. Needs an explicit justification
  (isolating the value of contact information; later replace with inferred contact) early, not
  only in Sec. V.
- G4. Terminology drifts (DLO / rod / elastic rod; haptic / tactile / F/T; edge / ring / contact
  point). See Sec. 5.
- G5. The intro's contributions and the hypotheses are still outlines; the prose intro ends with a
  roadmap paragraph instead (low value in a 5-page paper).

**Title / abstract**
- T1. Title is generic: says neither "vision-free/haptic", "tip pose", nor "contact as a joint".
- A1. Abstract: no hypothesis, no method, no (preliminary) result; the ad-hoc-joint idea is said
  twice; "when no contact with the environment is acceptable" is awkward; "we propose the use of
  haptic sensors to perform manipulation" is vague.

**Intro (prose part)**
- I1. Para 1 is a generic DLO definition: costs space, says nothing about this paper.
- I2. Typos/grammar: "the that of", "The Different subsets", "differ on", "propreioception",
  "computationally estimating".
- I3. "a single point in the environment, i.e., an edge of an object": a point is not an edge.
- I4. "relatively high elasticity and resistance to external forces": imprecise (stiffness vs.
  elastic range); Nitinol's relevant property is superelasticity (large recoverable strain).
- I5. Claims about camera failure under clutter/occlusion are uncited in the intro.
- I6. "prove or refute the hypotheses": experiments support or falsify (RSS wording).

**Related work (prose part)**
- R1. "A large, body", "manipulations tasks", "11373832.Another" (missing space), "torque forces".
- R2. "Contact-aided motion planning is mostly useful for soft continuum and soft robots":
  unsupported and arguably false; it also undercuts the paper (a rod is not a robot).
- R3. Prose paragraphs and outline subsections overlap; the gap statements live only in the
  outlines.
- R4. Bib duplicates: `sanchez2018survey` and `sanchez_robotic_2018` (same survey?). Check.

**Problem / hypotheses**
- P1. Section is titled "Preliminaries"; intro references `sec:problem` (undefined label).
- H1a. As written, H1 ($\Rfree\subsetneq\Rcon$) is close to trivially true (allowing contact
  relaxes a constraint, so $\Rfree\subseteq\Rcon$ always); only strictness and size are at stake.
  Risk: low "Value of Hypothesis". Needs a quantitative, non-obvious form.
- H2a. H2 is the strongest hypothesis but has no numbers (tolerance, "significant").
- H3a. H3 depends on a controller that is not designed yet; "Feasibility of Conclusion" risk.
