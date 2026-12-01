"""Scene USD lookup shared by the teleop script and the occupancy map exporter."""

SCENES = {
    "full_warehouse": "/Isaac/Environments/Simple_Warehouse/full_warehouse.usd",
    "flat_grid": "/Isaac/Environments/Grid/default_environment.usd",
}


def scene_usd(assets_root: str, scene: str) -> str:
    """Return the USD path for ``scene`` under an Isaac Sim asset root."""
    try:
        relative = SCENES[scene]
    except KeyError:
        raise ValueError(
            f"unknown scene {scene!r}; choose one of: {', '.join(sorted(SCENES))}"
        ) from None
    return assets_root + relative
