## III. ESTIMATION AND UNCERTAINTY-AWARE CONTROL

The comparison uses a common state estimator and manipulation controller, with the treatment of measurement covariance as the experimental factor. We distinguish three quantities: measurement-noise covariance, posterior estimation-error covariance, and predicted physical-state covariance along the control horizon. These quantities are related but are not interchangeable. The following development establishes the assumptions underlying their use and identifies how covariance adaptation can affect a control decision.

### A. Observation Model and Covariance Adaptation

While the object is held, its position is represented by an uncertain displacement \(b_k\in\mathbb R^3\) relative to the tool frame. With encoder-derived tool position \(t(q_k)\) and rotation \(T(q_k)\), the object position is

\[
p_k=t(q_k)+T(q_k)b_k,\qquad
b_{k+1}=b_k+w_k,\quad
\operatorname{Cov}(w_k)=Q_b\Delta t. \tag{1}
\]

The estimator treats the supplied tool transform as known. Its uncertainty therefore describes localization conditional on that transform; motion uncertainty in the planning forecast is modeled separately. The random-walk model applies during attachment and does not describe post-release object dynamics.

A synchronized world-position observation from camera \(i\) is transformed into the tool frame as \(z_k^{(i)}=T(q_k)^\top(y_k^{(i)}-t(q_k))\). The resulting observation model is

\[
z_k^{(i)}=b_k+v_k^{(i)},\qquad
R_k^{(i)}=s_k\bar R_k^{(i)},\quad i\in\{1,2\}, \tag{2}
\]

where \(\bar R_k^{(i)}\) denotes the nominal geometry-dependent covariance shape and \(s_k\) is a shared variance multiplier. Thus, “fixed covariance” denotes a fixed noise multiplier, not a covariance matrix that is independent of camera geometry. The fixed variant uses \(\hat s_k=1\). The adaptive variant estimates one common multiplier; it does not identify arbitrary camera-specific covariance matrices or process noise.

Subtracting synchronized observations eliminates the unknown displacement: \(d_k=z_k^{(1)}-z_k^{(2)}\). If the errors are conditionally zero mean, with cross-covariance \(C_k=\operatorname{Cov}(v_k^{(1)},v_k^{(2)})\), then

\[
\operatorname{Cov}(d_k)
=R_k^{(1)}+R_k^{(2)}-C_k-C_k^\top. \tag{3}
\]

Under independent camera errors satisfying (2), define \(S_k=\bar R_k^{(1)}+\bar R_k^{(2)}\). For known positive-definite shapes, the statistic

\[
\tilde s_k=\frac{1}{3}d_k^\top S_k^{-1}d_k
\quad\text{satisfies}\quad
\mathbb E[\tilde s_k]=s_k. \tag{4}
\]

This follows from \(\mathbb E[d_k^\top S_k^{-1}d_k]=\operatorname{tr}(S_k^{-1}\mathbb E[d_kd_k^\top])=3s_k\). For Gaussian errors, \(3\tilde s_k/s_k\sim\chi_3^2\), giving \(\operatorname{Var}(\tilde s_k)=2s_k^2/3\). The use of redundant observations to estimate measurement noise has established precedents; the present estimator is a restricted scalar covariance-matching construction, rather than a new adaptive filtering formulation. See [Ge et al.](https://doi.org/10.3390/s19061371).

For each available synchronized pair, the implementation updates

\[
\hat s_k=\operatorname{clip}_{[1,100]}
\big[(1-\lambda)\hat s_{k^-}+\lambda\tilde s_k\big],
\qquad \lambda=0.2, \tag{5}
\]

and uses the updated multiplier for both observations in that capture. Here \(k^-\) denotes the most recent adaptation update, which need not be the preceding control tick. With fewer than two observations, the multiplier is held constant. Individual available observations can still update the state.

The smoothing rule creates an explicit tracking–variability tradeoff. For the corresponding unclipped recursion, independent pair statistics, and a constant scale \(s_\star\) after a change, the expected error after \(m\) paired updates is

\[
\mathbb E[\hat s_m]-s_\star
=(1-\lambda)^m\big(\mathbb E[\hat s_0]-s_\star\big),
\qquad
\operatorname{Var}(\hat s_\infty)
=\frac{\lambda}{2-\lambda}\frac{2s_\star^2}{3}. \tag{6}
\]

The first identity follows by iterating the mean recursion; the second follows by solving its stationary variance recursion. Consequently, the adaptation timescale is measured in received camera pairs, not elapsed wall-clock time. An outage suspends scale learning. Equation (6) is an idealized characterization, not an exact description of the clipped estimator: the lower bound can introduce upward bias near nominal conditions, and the upper bound limits the represented degradation.

In the implementation, nominal covariance shapes are evaluated at noisy measured positions. They are therefore plug-in estimates rather than the known shapes assumed in (4). Correlated errors, common bias, or asynchronous observations introduce further departures. A common bias can cancel in the camera difference while remaining in the fused estimate. These limitations motivate direct evaluation of posterior uncertainty rather than treating the learned scale as a calibration certificate.

### B. Posterior Consistency and Horizon Prediction

The held-object filter predicts \(\hat b_k^-=\hat b_{k-1}^+\) and \(P_k^-=P_{k-1}^++Q_b\Delta t\). Available observations are assimilated sequentially. For each observation, with the current prior denoted by \((\hat b^-,P^-)\), the update is

\[
\begin{aligned}
K&=P^-(P^-+\hat s_k\bar R_k^{(i)})^{-1},\\
\hat b^+&=\hat b^-+K(z_k^{(i)}-\hat b^-),\\
P^+&=(I-K)P^-(I-K)^\top
      +K\hat s_k\bar R_k^{(i)}K^\top.
\end{aligned} \tag{7}
\]

The Joseph covariance form is followed by numerical symmetrization and positive-semidefinite safeguarding. In the absence of observations, only prediction is performed. In world coordinates, the conditional position covariance is \(P_k^p=T(q_k)P_kT(q_k)^\top\).

To distinguish reported uncertainty from actual error, let \(e^-=b-\hat b^-\) and \(e^+=b-\hat b^+\). The exact error identity is \(e^+=(I-K)e^- -Kv\). For a fixed gain and uncorrelated zero-mean prior and observation errors, the actual error covariance satisfies

\[
\Sigma^+=(I-K)\Sigma^-(I-K)^\top+KR^{\mathrm{true}}K^\top. \tag{8}
\]

Subtracting (7) gives

\[
\Sigma^+-P^+
=(I-K)(\Sigma^--P^-)(I-K)^\top
 +K(R^{\mathrm{true}}-\hat R)K^\top. \tag{9}
\]

Equation (9) separates inherited prior inconsistency from measurement-noise mismatch. Matching the latter does not necessarily remove the former. Moreover, the implemented adaptive gain depends on the current observations through (5). The fixed-gain independence assumptions behind (8) cannot therefore be applied unconditionally to the adaptive filter. Its reported covariance is an approximation that omits uncertainty in the learned noise scale and dependencies introduced by reusing the same observations for adaptation and fusion.

During an outage of duration \(\tau\), the reported grasp covariance grows as \(P(\tau)=P(0)+Q_b\tau\). Under the corresponding unbiased random-walk error model, the mismatch evolves as \(\Sigma(\tau)-P(\tau)=\Sigma(0)-P(0)+(Q_b^{\mathrm{true}}-Q_b)\tau\). Covariance growth alone thus does not establish consistency. For a correctly specified conditional Gaussian position error, the normalized squared error \(e^\top(P^p)^{-1}e\) follows \(\chi_3^2\). This supplies the reference for empirical ellipsoidal coverage and NEES, rather than an assumption imposed on the adaptive results.

The MPC forecast additionally models uncertainty in robot motion. Its nominal state is \(x=(q,b)\), with kinematic prediction \(q_{j+1}=q_j+\Delta t\,u_j\) and \(b_{j+1}=b_j\). For the zero-delay evaluation, the augmented deviation state contains physical joint deviation, physical grasp deviation, and grasp-estimation error. Linearized feedback and process noise propagate its covariance as

\[
\Omega_{j+1}^-=A_j\Omega_j^+A_j^\top+W_j. \tag{10}
\]

Predicted observations update the estimation-error component and its cross-covariances; the correction has zero physical-state rows. Receiving an observation can change the estimate, but does not instantaneously reduce physical dispersion. The physical-state block \(\Sigma_j^x\) is mapped to object-position covariance by \(\Pi_j=J_p(x_j)\Sigma_j^xJ_p(x_j)^\top\). This augmented output-feedback construction follows the mechanism used in [Messerer et al.](https://doi.org/10.1109/LCSYS.2022.3230552); it is not claimed as a new belief-propagation method.

Future observation information is approximated from public camera geometry and divided by the current noise multiplier. The future disturbance schedule is not available to the controller. At each control update, the covariance sequence, feedback gains, and object-position covariance projections are computed along an anchor control sequence and then held fixed within the nonlinear optimization. They are recomputed at the next control update. Thus, covariance is propagated along the horizon, but motion and future uncertainty are not jointly optimized in this comparison.

### C. Gaussian Margins and Local Control Sensitivity

Let \(n_{\ell j}\) be a unit normal of an obstacle supporting plane, oriented toward the admissible side, and \(h_{\ell j}\) its support value. The payload is conservatively represented by a sphere of radius \(r_o\). With deterministic clearance \(d_0\), the implemented object constraint is

\[
n_{\ell j}^\top\mu_j-h_{\ell j}
\ge r_o+d_0+
\kappa_\ell\sqrt{n_{\ell j}^\top\Pi_jn_{\ell j}+\epsilon},
\qquad \kappa_\ell=\Phi^{-1}(1-\alpha_\ell), \tag{11}
\]

where \(\epsilon>0\) is a numerical variance floor. For a fixed affine constraint and a correctly specified Gaussian position distribution, the corresponding expression without the floor is the deterministic reformulation of a scalar chance constraint; see [Boyd and Vandenberghe, Sec. 4.4.2](https://web.stanford.edu/~boyd/cvxbook/bv_cvxbook.pdf). The nonnegative floor enlarges the margin. The implementation allocates the object/table horizon budget uniformly across the corresponding stage constraints and uses a separate budget for input bounds. These allocations do not establish an empirical episode-level collision probability when the Gaussian forecast or geometry approximation is inaccurate.

The MPC minimizes a common expected-cost approximation,

\[
\min_U\;\sum_{j=0}^{N-1}
\left[\ell_{\mathrm{nom}}(x_j,u_j)
+\operatorname{tr}\!\left(W_x(x_j)\bar\Sigma_j^x\right)
+w_u\operatorname{tr}(\bar\Sigma_j^u)\right]
+\ell_f(x_N)+\operatorname{tr}\!\left(W_f(x_N)\bar\Sigma_N^x\right), \tag{12}
\]

subject to nominal kinematics, joint and input bounds, payload/table constraints, and deterministic gripper-envelope separation. Bars denote frozen forecast quantities. The nominal cost penalizes object-position, tool-orientation, joint-reference, and velocity-reference errors. The state uncertainty weights are obtained from first-order task-residual Jacobians. A frozen feedback-gain regularization term, constant in \(U\), is omitted from (12). The supporting planes are also fixed during each solve, and plan acceptance uses the same gripper supporting-plane certificates as the optimizer.

The statistical meaning of a margin depends on directional variance. Consider one exact affine constraint, with unbiased Gaussian position error and true projected variance \(v>0\). If the planned mean lies exactly on its tightened boundary using projected variance \(\hat v\), the actual one-sided violation probability is

\[
p_{\mathrm{viol}}=1-\Phi\!\left(\kappa\sqrt{\hat v/v}\right). \tag{13}
\]

Here \(\hat v\) includes any variance floor used in the margin. Equation (13) follows by standardizing the scalar projection of the error. Under these assumptions and for \(\alpha<1/2\), underestimating directional variance increases violation probability above the intended level, whereas overestimating it decreases that probability at the cost of a larger margin. Mean bias adds a shift to the standardized boundary, so covariance matching alone is insufficient. This scalar identity is an interpretation tool, not a collision guarantee for the nonlinear closed loop.

For a fixed normal, the differential of the margin is

\[
D m(\Pi)[\Delta\Pi]
=\frac{\kappa\,n^\top\Delta\Pi n}
 {2\sqrt{n^\top\Pi n+\epsilon}}. \tag{14}
\]

A positive-semidefinite covariance increase therefore cannot decrease this margin. However, reduced total covariance volume does not determine the sign or magnitude of its change along a particular normal. Estimator-wide calibration and control-relevant directional uncertainty must consequently be distinguished.

The connection to the optimal motion can be expressed locally. Let \(\theta\) collect covariance parameters, \(g_{\mathcal A}\) the active constraints, and \(\mathcal L\) the Lagrangian of (12). At a smooth local solution with a fixed active set, linearly independent active gradients, strict complementarity, and a nonsingular KKT matrix, differentiation of the stationarity and active-constraint equations gives

\[
\begin{bmatrix}
\nabla_{UU}^2\mathcal L & G_{\mathcal A}^\top\\
G_{\mathcal A} & 0
\end{bmatrix}
\begin{bmatrix}dU^*/d\theta\\d\nu^*/d\theta\end{bmatrix}
=-\begin{bmatrix}
\nabla_{U\theta}^2\mathcal L\\
\partial_\theta g_{\mathcal A}
\end{bmatrix}. \tag{15}
\]

Here \(G_{\mathcal A}=\partial_U g_{\mathcal A}\). This is a local implicit-differentiation result, not a global smoothness assumption. It applies within a region where supporting-plane choices and the active set remain unchanged. If the perturbed covariance affects neither the objective gradient nor active constraints, the local first-order motion response vanishes. In the implemented controller, however, the task Jacobians in \(W_x(x_j)\) depend on the candidate trajectory. Covariance can therefore influence the objective even when collision constraints are inactive. Furthermore, changing the estimator changes the estimated mean as well as its covariance, so a full adaptive-versus-fixed comparison is not a covariance-only perturbation.

Equations (4), (9), and (15) identify distinct links between noise adaptation, posterior uncertainty, and motion. None implies that an improvement in empirical coverage must improve a thresholded manipulation outcome. The experiments therefore assess estimator quality and task performance separately, while using a covariance-only planning probe to test one local link between them.
