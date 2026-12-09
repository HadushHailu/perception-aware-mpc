# Third-party notices

Files in `vendor/franka_emika_panda/` originate from Google DeepMind's
[MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie).

- Commit: `526cc497b73413ecd990200b926be9357c6e6b26`
- Subdirectory: `franka_emika_panda`
- License: Apache License 2.0
- [License text](vendor/franka_emika_panda/LICENSE)
- [Pinned provenance](vendor/franka_emika_panda/UPSTREAM.json)

Upstream files, copyright statements and license are retained. Scene generation
adds this project's table, object, obstacles and cameras at runtime.

Python dependencies retain their respective licenses. No distribution license
has yet been selected for this project's original code. The upstream Apache
license is not presented as a license for the whole repository.

Selected original numerical modules in `vendor/ofsmpc/` reproduce the
[authors’ output-feedback SMPC example](https://github.com/fmesserer/ofsmpc),
commit `6c94ee56a0cfd0b7195c8e2d9e6c948b9a8ff87e`. They retain Florian
Messerer’s MIT license and are unmodified; see [license](vendor/ofsmpc/LICENSE)
and [provenance](vendor/ofsmpc/UPSTREAM.json). This license applies to the
vendored files. Optional CasADi/IPOPT dependencies retain their own licenses.

`perception_mpc/benchmarks/patil_belief.py` independently implements numerical
equations from [Patil et al., ICRA 2014](https://rll.berkeley.edu/~sachin/papers/Patil-ICRA2014.pdf)
and its [mathematical appendix](https://rll.berkeley.edu/beliefopt/ICRA2014_appendix.pdf).
No author implementation is incorporated. Geometry and numerical solver details
are declared reconstruction choices, and this is not an admitted reproduction;
see the [implementation record](docs/PATIL_REFERENCE_IMPLEMENTATION.md).

`perception_mpc/benchmarks/patil_nonsmooth.py` independently implements a
structured sampled-branch numerical extension informed by
[Curtis and Overton, SIAM J. Optimization 2012](https://cs.nyu.edu/~overton/papers/pdffiles/sqpgs.pdf).
No author source code is incorporated, and their random-sampling convergence
theorem is not claimed for this deterministic implementation. See the
[numerical validation and limitations](docs/PATIL_NONSMOOTH_RESOLUTION.md).
