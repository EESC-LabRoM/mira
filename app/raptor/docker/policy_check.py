#!/usr/bin/env python3
import asyncio
import json
import os
from copy import copy

import l2f
import numpy as np
from foundation_policy import Raptor
from l2f import vector8 as vector

STEPS = 500
POLICY_INPUT_DIM = 22

device = l2f.Device()
rng = vector.VectorRng()
env = vector.VectorEnvironment()
ui = l2f.UI()
params = vector.VectorParameters()
state = vector.VectorState()
next_state = vector.VectorState()
observation = np.zeros(
    (env.N_ENVIRONMENTS, env.OBSERVATION_DIM), dtype=np.float32
)
policy = Raptor()

vector.initialize_rng(device, rng, 0)
vector.initialize_environment(device, env)
vector.sample_initial_parameters(device, env, params, rng)
vector.sample_initial_state(device, env, params, state, rng)


def render_message(action):
    ui_state = copy(state)
    for i, s in enumerate(ui_state.states):
        s.position[0] += i * 0.1
    return vector.set_state_action_message(
        device, env, params, ui, ui_state, action
    )


async def run(websocket):
    assert observation.shape == (8, env.OBSERVATION_DIM), observation.shape
    policy.reset()
    for step in range(STEPS):
        vector.observe(device, env, params, state, observation, rng)
        assert np.all(
            np.isfinite(observation)
        ), f"non-finite observation at step {step}"
        policy_input = observation[:, :POLICY_INPUT_DIM]
        assert policy_input.shape == (8, POLICY_INPUT_DIM), policy_input.shape
        action = policy.evaluate_step(policy_input)
        assert action.shape == (8, 4), action.shape
        assert np.all(np.isfinite(action)), f"non-finite action at step {step}"
        dts = vector.step(device, env, params, state, action, next_state, rng)
        assert (
            np.all(np.isfinite(dts)) and min(dts) > 0
        ), f"invalid dts at step {step}: {dts}"
        state.assign(next_state)
        if websocket is not None:
            await websocket.send(render_message(action))
            await asyncio.sleep(dts[-1])
    print(
        f"ok: {STEPS} steps, observation {observation.shape}, action {action.shape}, dt {dts[-1]:.4f}s"
    )


async def main():
    uri = os.environ.get("RAPTOR_UI_URL")
    if not uri:
        await run(None)
        return
    import websockets

    async with websockets.connect(uri) as websocket:
        handshake = json.loads(await websocket.recv())
        assert handshake["channel"] == "handshake", handshake
        ui.ns = handshake["data"]["namespace"]
        await websocket.send(vector.set_ui_message(device, env, ui))
        await websocket.send(
            vector.set_parameters_message(device, env, params, ui)
        )
        await websocket.send(render_message(np.zeros((8, 4))))
        await run(websocket)


if __name__ == "__main__":
    asyncio.run(main())
