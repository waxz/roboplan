# 26. Research frontier and open problems

*Level: PhD. Needs: the rest of the book. Papers: [READING.md](READING.md).*

## Arms

- **Speed**: SIMD/GPU planners (VAMP, cuRobo) plan in micro- to milliseconds; what algorithms become possible when
  collision checks are nearly free (dense, exhaustive, many-seed)?
- **Global optimality with collisions**: graphs of convex sets (GCS) and convex decompositions of free space (IRIS);
  scaling to high dimensions and cluttered, sensed scenes.
- **Constraints and contact**: planning on manifolds with singularities (closed chains), manipulation with contact
  switches, deformable objects.
- **Planning from perception**: point clouds and learned scene representations (SDFs, NeRF/Gaussian splats) as
  collision models; uncertainty-aware margins.
- **Learning + planning**: diffusion priors, learned samplers, VLA policies with planners as verifiers; certifying what
  a learned component proposes.

## Mobile robots

- Socially aware navigation, prediction-coupled planning in crowds; long-horizon planning in large, changing maps;
  multi-robot coordination at warehouse scale (MAPF with kinodynamics and uncertainty; the planning cookbook).

## Legged robots

- **Learned locomotion with guarantees**: safety filters, verified policies, recovery.
- **Perceptive and contact-rich locomotion**: stepping stones, climbing, loco-manipulation (legs as arms), multi-contact
  humanoids.
- **Model-based vs learned**: MPC with learned models, policies that imitate MPC, and when each wins; sim-to-real
  through identification (this project's PACE reproduction and GrandTour real-to-sim) vs randomisation.
- **Energy and actuators**: planning that accounts for heat, battery and actuator limits (motor cookbook).

## Cross-cutting

- **Benchmarks** that reflect deployment: tails, failures, held-out scenes, real hardware (chapter 24).
- **Reproducibility**: seeds, versions, exact models (compiled mass), open data.
- **Task and motion planning** with learned components at real-world scale.

## How to start a research project here

Follow the project's research workflow: audit what exists, survey the literature, write the plan, build a proof of
concept that measures the key claim, then write production code; and feed results back into the chapter (MIRROR.md).
