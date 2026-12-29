# CLAUDE.md

Guidance for a Claude session that sets this station up in the Viam sim sandbox. Read README.md for the task.

## The task, short

Camshafts go from two bins (intake, exhaust) into the 12 empty fixtures of a trough: odd fixtures take intake, even ones
exhaust, head end towards the bins. A part that was on the floor goes into the red reject bin. The `loading` service
scores the job; `done` is true when all 16 fixtures are right and nothing lies in a wrong place.

## Set it up (Viam MCP tools)

You need a Viam organization and location, the Viam MCP server and [`uv`](https://docs.astral.sh/uv/). Work in the
root of this repository and prepare the tools first:

```sh
uv venv --python 3.13 && uv pip install -r requirements.txt
```

1. **Machine.** `create_machine` in a location of your organization. Note the machine id.
2. **Scene File** `camshaft-loading-scene`, version `0.0.1`. Use the public copy in the organization
   simulation-assets, `5abeed3c-7781-4841-997c-21dacf8f9837/camshaft-loading-scene`. If it cannot be found, or to
   change the scene, build your own:
   ```sh
   .venv/bin/python assets/build_assets.py     # about 10 s; needs the DejaVu fonts (Debian/Ubuntu: fonts-dejavu-core)
   .venv/bin/python scripts/pack_scene.py      # writes dist/camshaft-loading-scene.tar.gz
   ```
   Upload it as a package of type `archive`: `begin_package_upload` with the exact size, PUT the file to the returned
   URL with the returned headers, then `finalize_package_upload`. Any package
   name will do: `--scene` in step 4 sets it. Your archive can differ from the published one in the
   compression of a few PNG files (it depends on the zlib library); the pictures are the same.
3. **Inline module.** `create_machine_inline_module` with the name `camshaft-loading` and the API
   `rdk:service:generic`, in Python. Note the returned module id (`namespace:name-xxxxxx`) and the model. Read the
   generated source (`read_inline_module_code`) and save two lines of it as `template.py`: the `class` line and the
   `MODEL:` line, without the line numbers but with their indentation. Note `version` (not `latest_version` or
   `module_version`); step 6 needs it.
4. **Config.** Generate it with your ids and put it on the machine:
   ```sh
   .venv/bin/python scripts/build_config.py --compact --scene ORG_ID/camshaft-loading-scene --version 0.0.1 \
       --service NAMESPACE:MODULE_NAME:MODEL_NAME > my-machine.json
   ```
   `ORG_ID` is the organization that holds the File. `--service` is the whole model triple, for example
   `my-org:camshaft-loading-1a2b3c:camshaft-loading`. `--load 2` or `--load 3` gives another pile. Set the config with
   `set_machine_config` (it replaces the whole config and needs the part's `revision` from `read_machine_config`, the
   one that is a time). For a Claude session that costs many tokens: the config is about 12 KB, and both tools return
   it twice. It is cheaper to have a person paste the file into the JSON view of the Viam app. The new config also
   replaces the service and the reload setting that step 3 added, so the module does not start until step 6.
5. **Start** with `start_simulation` and wait until `sim-world` answers `{"command": "status"}` with
   `booted: true`: one to two minutes. Before that the call fails with "no resource named sim-world". `loading` does
   not start yet; errors about it in the logs ("not registered", "config validation", "error adding modules") are
   normal until step 6. Always harmless: lines about downloading Python at error level, CUDA error 36, a failed
   `nvidia-smi`, a missing `scaling_governor` and "Unable to create PeerConnection with module".
6. **Service source.** With the machine running, save the source with `update_inline_module_code`, passing the version
   from step 3 as `base_version` **and the machine id**. The machine id deploys it; without it nothing starts. The
   source is about 17 KB and is sent whole. `loading` is ready in under a minute: `{"command": "status"}` answers.
   ```sh
   .venv/bin/python scripts/inline_source.py template.py > service.py
   ```
   Saving also adds two reload settings to the module's entry in the config, which changes the config's revision.
7. **Check** now, and after every later boot. `booted: true` is not enough: a known start-up fault of the module
   can leave a component unbuilt. Search `read_machine_logs` for `StreamTerminatedError` and check that every
   component is ready (`read_machine_status`). If one is not, stop and start the simulation.

### Choose another pile, or change the config later

1. `stop_simulation`, and wait until `read_simulation` says `terminated`.
2. Generate the config again, for example with `--load 2`, and set it as in step 4, with the new `revision`.
3. `start_simulation` and wait for `booted: true`. `loading` does not exist yet ("no resource named loading").
4. Save the source again with a small change, or the module does not start. The cheap way is
   `edit_inline_module_code` on one comment line, with the machine id and, as `base_version`, the version that your last
   save returned.
5. Do step 7 again.

## Check that it works

Commands go to `loading` with `run_docommand`; pictures come from `read_machine_api`, method `GetImages`, on the camera.

| Step | Expect |
|---|---|
| `{"command": "score"}` | 40 `in_bin`, 4 `seated`, `done` false, nothing blocking |
| camera `view-cell` | camshafts in both bins, four on the line in fixtures 1 to 4 |
| `{"command": "test_fill"}`, then `score` | 12 moved; 16 `seated`, 28 `in_bin`, `done` true |
| camera `view-trough` | 16 camshafts, slim and thick heads in turn, all heads on the bin side |
| `{"command": "reset"}`, then `score` | 40 `in_bin`, 4 `seated`, `done` false |

The first picture after a boot can fail with "no frame available yet" or show a blurred floor. Read it again.

The simulation is billed while it runs: `stop_simulation` when you are finished, and `read_simulation`
should then say `terminated`. It may also stop by itself after a long time without anything moving.

To use the station again, `start_simulation` is enough: as long as the config was not set again, `loading` comes back
by itself. Do step 7 again after it.

## Working on this repository

- `layout.py` holds every size, place and tolerance. Assets, config, service and tests read it.
- `loads.json` holds the three piles. They were recorded in the sandbox: the parts were dropped into the bins in layers
  and their poses read once they lay still. Changing the shape of a part, the bins or the friction means recording them
  again.
- `machine.json` is generated with placeholders: `scripts/build_config.py > machine.json`. Do not edit it by hand.
- Changing the shape of a part or a fixture changes how parts seat. That has to be measured again in the sandbox.
- Tests: `.venv/bin/python -m pytest -q`, no simulator needed.
- Do not add third-party meshes or textures unless they may be passed on; list them in NOTICE.md.
