# TEASER++ Windows Fork - Git Workflow

## Overview
This repository is a Windows-compatible fork of MIT-SPARK/TEASER-plusplus with MSVC compilation fixes.

## Repository Structure
- **upstream**: `https://github.com/MIT-SPARK/TEASER-plusplus.git` (original MIT-SPARK repo)
- **origin**: `https://github.com/YOUR-COMPANY/TEASER-plusplus-windows.git` (your fork)
- **Branch strategy**:
  - `master` - tracks upstream/master (pristine)
  - `windows-msvc` - your Windows compatibility branch (main working branch)
  - `feature/*` - feature branches for additional work

## Initial Setup (One-time)

### 1. Create Your Fork on GitHub
```bash
# On GitHub: Fork MIT-SPARK/TEASER-plusplus to YOUR-COMPANY/TEASER-plusplus-windows
```

### 2. Configure Remotes
```bash
cd m:\Z\bloomce\ext\teaser

# Rename current remote to 'upstream'
git remote rename origin upstream

# Add your fork as 'origin'
git remote add origin https://github.com/YOUR-COMPANY/TEASER-plusplus-windows.git

# Verify
git remote -v
# Should show:
#   upstream  https://github.com/MIT-SPARK/TEASER-plusplus.git (fetch)
#   upstream  https://github.com/MIT-SPARK/TEASER-plusplus.git (push)
#   origin    https://github.com/YOUR-COMPANY/TEASER-plusplus-windows.git (fetch)
#   origin    https://github.com/YOUR-COMPANY/TEASER-plusplus-windows.git (push)
```

### 3. Create Windows Compatibility Branch
```bash
# Create and switch to windows-msvc branch
git checkout -b windows-msvc

# Stage all your changes
git add .gitignore
git add teaser/CMakeLists.txt
git add teaser/src/linalg.h
git add teaser/src/registration.cc
git add teaser_osg_wrapper.h
git add teaser_osg_wrapper.cpp
git add teaser_osg_example.cpp
git add README_OSG_WRAPPER.md

# Commit with clear message
git commit -m "Add Windows/MSVC compatibility and OSG wrapper

Changes:
- Fix OpenMP loop variables for MSVC (linalg.h, registration.cc)
- Add /bigobj flag for large object files (teaser/CMakeLists.txt)
- Add OSG wrapper for osg::Vec3d and osg::Matrixd types
- Update .gitignore to track PMC source modifications

Note: PMC dependency fixes are applied during CMake FetchContent.
See build/_deps/pmc-src/ for runtime patches.

Tested on: Windows 11, MSVC 2022, CMake 3.28"
```

### 4. Push to Your Fork
```bash
# Push windows-msvc branch to your fork
git push -u origin windows-msvc

# Also push master to keep it in sync with upstream
git checkout master
git push -u origin master
```

## Regular Workflow: Syncing with Upstream

### When Upstream Updates (Every Few Months)

```bash
# 1. Fetch latest from upstream
git fetch upstream

# 2. Update your local master
git checkout master
git merge upstream/master --ff-only
git push origin master

# 3. Rebase your windows-msvc branch
git checkout windows-msvc
git rebase master

# 4. Handle any conflicts (if they occur)
# Edit conflicted files, then:
git add <resolved-files>
git rebase --continue

# 5. Force push (rebase rewrites history)
git push origin windows-msvc --force-with-lease

# 6. Rebuild and test
cmake --build build --config Release
# Run tests...
```

### Making New Changes

```bash
# Always work from windows-msvc branch
git checkout windows-msvc

# Create feature branch for new work (optional, but recommended)
git checkout -b feature/my-new-feature

# Make changes, test, commit
git add <files>
git commit -m "Add feature X"

# Merge back to windows-msvc
git checkout windows-msvc
git merge feature/my-new-feature

# Push to your fork
git push origin windows-msvc
```

## PMC Dependency Handling

**Important**: PMC is fetched via CMake FetchContent, so your fixes are NOT in git.

### Option A: Document Patches (Recommended for now)
Create `PMC_WINDOWS_PATCHES.md` documenting all PMC changes.

### Option B: Fork PMC Too (If PMC changes frequently)
```bash
# Fork https://github.com/jingnanshi/pmc to YOUR-COMPANY/pmc-windows
# Update teaser/CMakeLists.txt to point to your PMC fork:
FetchContent_Declare(
  pmc
  GIT_REPOSITORY https://github.com/YOUR-COMPANY/pmc-windows.git
  GIT_TAG windows-msvc
)
```

## Conflict Resolution Tips

### Common Conflict Areas
1. **CMakeLists.txt** - Upstream may change build config
   - Keep both changes, merge carefully
2. **linalg.h / registration.cc** - Upstream may refactor OpenMP code
   - Ensure loop variables remain signed types
3. **New OpenMP code** - Upstream may add new parallel loops
   - Apply same fixes: use `int`/`long long` instead of `size_t`

### Conflict Resolution Strategy
```bash
# During rebase conflict:
git status  # See conflicted files

# Edit files to resolve conflicts
# Look for <<<<<<< HEAD markers

# Test that it still compiles
cmake --build build --config Release

# Continue rebase
git add <resolved-files>
git rebase --continue
```

## Contributing Back to Upstream

If your Windows fixes are generic enough, consider contributing back:

```bash
# Create a clean branch from upstream master
git checkout master
git checkout -b feature/windows-compatibility

# Cherry-pick only the TEASER++ core changes (not OSG wrapper)
git cherry-pick <commit-hash-for-linalg.h>
git cherry-pick <commit-hash-for-registration.cc>
git cherry-pick <commit-hash-for-CMakeLists.txt>

# Create Pull Request to MIT-SPARK/TEASER-plusplus
# This helps the community and reduces your maintenance burden!
```

## License Compliance

TEASER++ uses MIT License. Your obligations:
1. ✅ Include original LICENSE file (already present)
2. ✅ Include copyright notice in documentation
3. ✅ State modifications made (this file serves that purpose)

Example notice for your commercial package:
```
This software includes TEASER++ (https://github.com/MIT-SPARK/TEASER-plusplus)
Copyright (c) 2020 Massachusetts Institute of Technology
Licensed under MIT License - see TEASER_LICENSE.txt

Modifications for Windows/MSVC compatibility by YOUR-COMPANY.
```

## Troubleshooting

### "Your branch and 'origin/windows-msvc' have diverged"
```bash
# After rebase, histories differ - this is expected
git push origin windows-msvc --force-with-lease
```

### "Cannot rebase: You have unstaged changes"
```bash
# Stash changes, rebase, then reapply
git stash
git rebase master
git stash pop
```

### Build fails after upstream sync
```bash
# Check if upstream changed OpenMP usage
git diff master windows-msvc -- teaser/src/

# Re-apply Windows fixes if needed
# Test thoroughly
```

## Quick Reference

```bash
# Sync with upstream
git fetch upstream && git checkout master && git merge upstream/master --ff-only && git push origin master

# Update windows-msvc
git checkout windows-msvc && git rebase master && git push origin windows-msvc --force-with-lease

# Check what changed upstream
git log master..upstream/master --oneline

# See your modifications
git diff master windows-msvc
```

## Maintenance Schedule

Recommended sync frequency:
- **Monthly**: Check for upstream updates
- **Before major release**: Full sync and test
- **When issues arise**: Check if upstream fixed it

## Contact

For questions about this fork: [your-team@company.com]
For TEASER++ issues: https://github.com/MIT-SPARK/TEASER-plusplus/issues
