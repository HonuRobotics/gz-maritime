/*
 * Copyright (C) 2026 Honu Robotics
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 */
// Registers the WaterOptics and silt components. Every plugin that reads or writes it
// links this library, so the registration runs as soon as one is loaded,
// including in a GUI or sensors process that receives it in the scene state.
#include "gz/sim/components/Silt.hh"
#include "gz/sim/components/UnderwaterRendering.hh"
#include "gz/sim/components/WaterOptics.hh"
