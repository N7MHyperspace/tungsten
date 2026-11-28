# tungsten

Physically based simulation and sound in the browser: C17 compiled to
WebAssembly with Emscripten, rendered with SDL2.

The repository holds two independent projects:

| Folder | What it is | Status |
|---|---|---|
| [`2d/`](2d/README.md) | **2D version**: rigid rectangles (Box2D 3.2 + Flecs ECS) with real material properties, contact mechanics, and a physically based acoustic simulation of the scene (modal synthesis, friction, structure-borne and air-borne sound, spatial listener). | Starting point of the project, kept as is (tag `v1-2d-box2d`). |
| [`3d/`](3d/README.md) | **3D version**: a custom physics library with soft bodies (interchangeable XPBD-FEM, implicit variational FEM and Vertex Block Descent solvers), thermal energy that changes mechanical properties, a first-person camera in a closed room, and audio coupled to the physics. | In development, phase by phase. |

Each folder builds on its own:

```bash
cd 2d   # or: cd 3d
./build.sh      # WebAssembly build
./serve.sh      # then open the printed URL
```

Requirements (both projects): CMake ≥ 3.24, make, gcc, git, Python 3 and the
[Emscripten SDK](https://emscripten.org) in `~/emsdk`. See each project's
README for details.
