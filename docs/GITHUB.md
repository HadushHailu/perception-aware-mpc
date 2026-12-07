# Publishing the repository

The repository root contains README.md, configs/, tests/ and the nested Python
package. Local Git is initialized on branch main. The origin remote is
`git@github.com:HadushHailu/perception-aware-mpc.git`.

Review and commit:

```bash
git status --short
git add .
git diff --cached --stat
git commit -m "Organize perception-aware MPC research prototype"
```

Choose a distribution license for the original code if you intend to grant reuse
rights. Keep the vendored license and notices. Ignore rules exclude environments,
raw outputs, generated models and credentials. Curated results and source snapshots
are included.

Check the configured remote and publish:

```bash
git remote -v
git push -u origin main
```

The largest included mesh is under 4 MB; current assets do not require Git LFS.
GitHub Actions runs tests after publication. Check GitHub for workflow outcomes;
a local test pass does not establish a remote CI pass.
