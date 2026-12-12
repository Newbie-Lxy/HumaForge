"""Scene-scoped reliable USD output for particle rendering/state diagnostics."""


class UsdReadback:
    def __init__(self):
        import carb
        self.settings = carb.settings.get_settings()
        values = {"/physics/suppressReadback": False, "/physics/updateToUsd": True,
                  "/physics/updateParticlesToUsd": True, "/physics/updateVelocitiesToUsd": True,
                  "/physics/enableParticleAuthoring": True}
        self.previous = {key: self.settings.get(key) for key in values}
        for key, value in values.items():
            self.settings.set_bool(key, value)

    def sync(self):
        from omni.physx import get_physx_interface
        get_physx_interface().update_transformations(False, True, True)

    def close(self):
        for key, value in self.previous.items():
            if value is None:
                self.settings.destroy_item(key)
            else:
                self.settings.set(key, value)
