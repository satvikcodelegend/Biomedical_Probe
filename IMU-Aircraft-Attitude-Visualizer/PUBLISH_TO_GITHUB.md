# Publish this project to GitHub

1. Sign in to GitHub and create a **new empty repository** named `IMU-Aircraft-Attitude-Visualizer`.
2. Do not initialize it with a README, license or `.gitignore` because those files are already in this folder.
3. Open Terminal and move into the extracted project folder:

```bash
cd /path/to/IMU-Aircraft-Attitude-Visualizer
```

4. Initialize Git and push the first commit (replace `YOUR_GITHUB_USERNAME`):

```bash
git init
git add .
git commit -m "Initial release: IMU-driven 3D aircraft attitude visualizer"
git branch -M main
git remote add origin https://github.com/YOUR_GITHUB_USERNAME/IMU-Aircraft-Attitude-Visualizer.git
git push -u origin main
```

5. On GitHub, open the repository Settings and confirm the visibility you want (Public if you intend it to be open source).
6. Add real board and display photographs to `assets/`, then commit them:

```bash
git add assets/
git commit -m "Add hardware and interface photos"
git push
```

## Before making it public

- Review the Waveshare and font third-party notices.
- Confirm you are comfortable publishing the complete driver sources.
- Add your own project screenshots; do not present concept images as actual output.
- Build and upload the reorganized sketch once on the target board. The original flat sketch was supplied as working by the project owner, but this packaged folder has not been compiled in this environment.
- If you have changed the firmware since creating the uploaded ZIP, replace the packaged `.ino` with the latest tested version before pushing.
