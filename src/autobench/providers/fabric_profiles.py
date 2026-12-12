"""Explicit engineering candidates, not fits to measured fabric specimens.

107.3 has isotropic surface elasticity; woven warp/weft anisotropy and filled
quilts are not represented by these presets. Physical and render thickness
are independent of contact offsets.
"""

PROFILES = {
    "cotton_jersey": dict(areal_density_g_m2=180., thickness_m=.0007,
                         youngs_modulus_pa=3.e5, bend_rigidity_n_m=3.e-5,
                         dynamic_friction=.6),
    "cotton_woven": dict(areal_density_g_m2=140., thickness_m=.0004,
                        youngs_modulus_pa=1.e6, bend_rigidity_n_m=2.e-5,
                        dynamic_friction=.5),
    "terry_towel": dict(areal_density_g_m2=450., thickness_m=.002,
                       youngs_modulus_pa=2.e5, bend_rigidity_n_m=1.e-4,
                       dynamic_friction=.7),
    "bedding_sheet": dict(areal_density_g_m2=160., thickness_m=.0005,
                         youngs_modulus_pa=8.e5, bend_rigidity_n_m=3.e-5,
                         dynamic_friction=.5),
}


def surface_material(name):
    if name not in PROFILES:
        raise ValueError("Unsupported fabric profile; filled quilts require a layered/compression model")
    p = PROFILES[name]
    t = p["thickness_m"]
    return dict(surface_thickness=t, density=p["areal_density_g_m2"]*.001/t,
                youngs_modulus=p["youngs_modulus_pa"], poissons_ratio=.3,
                surface_bend_stiffness=p["bend_rigidity_n_m"]/t**3,
                dynamic_friction=p["dynamic_friction"])
