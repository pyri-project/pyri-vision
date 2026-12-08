"""The variable tags of pyri-vision (pyri.plugins.variable_tags plugin)"""

from pyri.plugins.variable_tags import PyriVariableTagsPluginFactory, TagCategoryInfo, TagDefinitionInfo


class VisionVariableTagsPluginFactory(PyriVariableTagsPluginFactory):
    def get_plugin_name(self):
        return "pyri-vision"

    def get_tag_categories(self):
        return [
            TagCategoryInfo(
                "image_sequence",
                "The bundle is a captured image sequence: images (kind:image), and their system states",
                "#b07aa1",
                open_names=True,
                bundle_attribute=True,
            ),
            TagCategoryInfo(
                "image_capture",
                "The bundle is one captured image and the system state captured with it",
                "#76b7b2",
                open_names=True,
                bundle_attribute=True,
            ),
        ]

    def get_tag_definitions(self):
        return [
            TagDefinitionInfo("kind", "image", "An image (com.robotraconteur.image.CompressedImage)"),
            TagDefinitionInfo("kind", "image_roi", "A region of interest in an image (BoundingBox2D)"),
            TagDefinitionInfo("kind", "image_template", "A template image, to find an object in an image"),
            TagDefinitionInfo("kind", "camera_calibration_intrinsic", "A camera's intrinsic calibration"),
            TagDefinitionInfo("kind", "camera_calibration_extrinsic", "A camera's pose in the world"),
            TagDefinitionInfo("kind", "robot_origin_calibration", "A robot's origin (base) pose in the world"),
        ]


def get_variable_tags_factory():
    return VisionVariableTagsPluginFactory()
