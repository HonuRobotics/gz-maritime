# Waves

One wave field is shared by everything that needs it: physics, the renderer,
and future sensors. Wave models are plugins, and nothing that reads the waves
depends on a particular model, so adding a new wave model changes nothing
else. The full architecture, requirements and the guide to adding a wave
model are in
[WAVES_DESIGN.md](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/WAVES_DESIGN.md).

Note: We'll probasbly move the md into the docs in Part 2 of docs refactor. 
