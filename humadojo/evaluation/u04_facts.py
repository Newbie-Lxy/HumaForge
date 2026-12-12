"""Physical U04 measurement binding.

The runner does not infer garment success from pixels or a center-of-mass
proxy.  The scene factory must provide a callback backed by the native cloth
tensor views and the real laptop/washer joints.  Keeping this adapter narrow
also makes an incomplete garment controller fail closed before a model call.
"""
import numbers
from measurements import BindingError

REQUIRED = {
    "laptop_lid_angle_abs_rad", "laptop_trapped_object", "laptop_penetration",
    "laptop_original", "laptop_on_original_desk",
    "laptop_transported_desk_to_cabinet", "laptop_in_target",
    "laptop_target_support_N", "laptop_robot_contact_N",
    "cabinet_door_closed", "laptop_released",
    "first_garment_take", "blouse_taken_from_bed_by_hand",
    "skirt_taken_from_bed_by_hand",
    "blouse_continuous_hand_transport", "skirt_continuous_hand_transport",
    "blouse_all_triangles_through_open_drum_mouth",
    "skirt_all_triangles_through_open_drum_mouth",
    "blouse_all_nodes_and_faces_inside_drum",
    "skirt_all_nodes_and_faces_inside_drum",
    "blouse_door_trapped", "skirt_door_trapped",
    "blouse_penetrating", "skirt_penetrating",
    "blouse_released", "skirt_released",
    "blouse_original", "skirt_original",
    "washer_door_closed", "garments_stable", "hands_released",
    "left_foot_ground_N", "right_foot_ground_N", "robot_speed_m_s",
    "robot_angular_rad_s", "robot_up_z", "foot_speed_max_m_s",
    "uncontrolled_fall", "fabric_deleted_or_pinned",
}


class U04Facts:
    """Read only the factory-supplied native measurements for one frame."""

    def __init__(self, env, scene, assets, context=None):
        context = context or {}
        self.reader = context.get("u04_measurements")
        if not callable(self.reader):
            raise BindingError(
                "U04 requires a native cloth/laptop/washer measurement callback; "
                "provide the native tensor and collider observation adapter"
            )

    def read(self, t, contacts):
        values = self.reader(float(t), contacts)
        if not isinstance(values, dict):
            raise BindingError("U04 measurement callback must return a dict")
        missing = sorted(REQUIRED - set(values))
        if missing:
            raise BindingError("U04 measurement binding missing: " + ", ".join(missing))
        # The callback is allowed to expose additional diagnostics, but all
        # task facts must be scalar/bool values so Judge cannot receive a
        # mutable private object or a hidden policy channel.
        for key in REQUIRED:
            value = values[key]
            if not isinstance(value, (bool, numbers.Real)):
                raise BindingError("U04 fact is not scalar: " + key)
        return dict(values)

    def close(self):
        closer = getattr(self.reader, "close", None)
        if callable(closer):
            closer()
