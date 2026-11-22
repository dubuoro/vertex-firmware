"""Tests for the layering check.

Run from the repository root as
`python -m unittest discover -s tools/tests -t tools -p "test_check_layering.py"`.
"""

import unittest

import check_layering as layering


class Classify(unittest.TestCase):
    def test_platform_sources(self):
        self.assertEqual(layering.classify("targets/esp32s3/platform/Pins.hpp"), ("platform", None))

    def test_a_targets_platform_directory_is_a_platform(self):
        self.assertEqual(
            layering.classify("targets/stm32g0/platform/Board.cpp"), ("platform", None)
        )

    def test_layer_sources_in_src_and_include(self):
        self.assertEqual(layering.classify("lib/motion/src/Planner.cpp"), ("layer", "motion"))
        self.assertEqual(layering.classify("lib/web/include/vertex/web/Routes.hpp"), ("layer", "web"))

    def test_composition_roots_and_tests_are_unrestricted(self):
        for path in ("targets/esp32s3/main.cpp", "targets/host/main.cpp", "test/test_x.cpp"):
            self.assertEqual(layering.classify(path), ("unrestricted", None))


class CheckInclude(unittest.TestCase):
    def test_vendor_header_outside_platform_is_reported(self):
        problems = layering.check_include("lib/motion/src/Planner.cpp", 3, "freertos/FreeRTOS.h")
        self.assertEqual(len(problems), 1)
        self.assertIn("vendor header", problems[0])

    def test_vendor_header_inside_platform_is_allowed(self):
        self.assertEqual(
            layering.check_include("targets/esp32s3/platform/X.cpp", 3, "driver/gpio.h"), []
        )

    def test_stm32_headers_are_vendor(self):
        self.assertTrue(layering.is_vendor("stm32g0xx_hal.h"))

    def test_our_hal_is_not_vendor_but_a_bare_hal_is(self):
        self.assertFalse(layering.is_vendor("vertex/hal/IClock.hpp"))
        self.assertTrue(layering.is_vendor("hal/gpio_ll.h"))

    def test_upward_dependency_is_reported(self):
        problems = layering.check_include("lib/motion/src/Planner.cpp", 4, "vertex/web/Routes.hpp")
        self.assertEqual(len(problems), 1)
        self.assertIn("upward dependency", problems[0])

    def test_downward_dependencies_are_allowed(self):
        self.assertEqual(
            layering.check_include("lib/web/src/Routes.cpp", 1, "vertex/app/Controller.hpp"), []
        )
        self.assertEqual(
            layering.check_include("lib/motion/src/A.cpp", 1, "vertex/hal/IClock.hpp"), []
        )
        self.assertEqual(
            layering.check_include("lib/toolhead/src/A.cpp", 1, "vertex/thermal/Pid.hpp"), []
        )

    def test_a_layer_may_include_itself(self):
        self.assertEqual(layering.check_include("lib/motion/src/A.cpp", 1, "vertex/motion/B.hpp"), [])

    def test_sibling_modules_do_not_include_each_other(self):
        problems = layering.check_include("lib/motion/src/A.cpp", 1, "vertex/thermal/Pid.hpp")
        self.assertEqual(len(problems), 1)
        self.assertIn("sibling dependency", problems[0])

    def test_composition_layers_do_not_include_each_other(self):
        problems = layering.check_include("lib/toolhead/src/A.cpp", 1, "vertex/app/Controller.hpp")
        self.assertEqual(len(problems), 1)
        self.assertIn("sibling dependency", problems[0])

    def test_core_is_a_layer_and_cannot_reach_up(self):
        problems = layering.check_include("lib/core/include/vertex/core/Ring.hpp", 1, "vertex/hal/IClock.hpp")
        self.assertEqual(len(problems), 1)
        self.assertIn("upward dependency", problems[0])

    def test_unknown_layer_directory_is_reported(self):
        problems = layering.check_include("lib/widgets/src/A.cpp", 1, "vertex/core/Ring.hpp")
        self.assertEqual(len(problems), 1)
        self.assertIn("not a layer", problems[0])

    def test_include_of_unknown_layer_is_reported(self):
        problems = layering.check_include("lib/app/src/A.cpp", 1, "vertex/config/Limits.hpp")
        self.assertEqual(len(problems), 1)
        self.assertIn("not in LAYER_RANKS", problems[0])

    def test_a_layer_may_not_include_one_its_image_does_not_compile(self):
        # toolhead is only in the stm32g0 image, which has no motion.
        problems = layering.check_include("lib/toolhead/src/A.cpp", 1, "vertex/motion/Planner.hpp")
        self.assertEqual(len(problems), 1)
        self.assertIn("not every image", problems[0])

    def test_a_shared_layer_may_not_include_a_main_board_only_layer(self):
        # proto is in both images; storage only in esp32s3.
        problems = layering.check_include("lib/proto/src/A.cpp", 1, "vertex/storage/Blob.hpp")
        self.assertEqual(len(problems), 1)

    def test_thermal_may_not_depend_on_the_bus(self):
        for header in ("vertex/proto/Frame.hpp", "vertex/hal/ICanBus.hpp"):
            problems = layering.check_include("lib/thermal/src/Guard.cpp", 1, header)
            self.assertTrue(problems, header)
        self.assertEqual(
            layering.check_include("lib/thermal/src/Guard.cpp", 1, "vertex/hal/IHeater.hpp"), []
        )

    def test_targets_only_list_known_layers(self):
        for layers in layering.TARGETS.values():
            self.assertLessEqual(layers, set(layering.LAYER_RANKS))

    def test_reaching_into_a_platform_is_reported_outside_roots(self):
        problems = layering.check_include("lib/app/src/Controller.cpp", 2, "platform/esp32s3/X.hpp")
        self.assertEqual(len(problems), 1)
        self.assertIn("reaches into a platform", problems[0])

    def test_a_composition_root_may_reach_into_a_platform(self):
        self.assertEqual(
            layering.check_include("targets/esp32s3/main.cpp", 2, "platform/esp32s3/X.hpp"), []
        )


def exists_in(*paths):
    return lambda rel: rel in paths


class LayerAllowlist(unittest.TestCase):
    def test_an_unlisted_third_party_header_in_a_layer_is_reported(self):
        for header in ("lwip/sockets.h", "ff.h", "cJSON.h", "sys/socket.h", "pthread.h", "tusb.h"):
            problems = layering.check_include("lib/web/src/A.cpp", 1, header)
            self.assertEqual(len(problems), 1, header)
            self.assertIn("not on the allowlist", problems[0])
            self.assertIn("ALLOWED_STD_HEADERS", problems[0])

    def test_allowed_standard_headers_pass(self):
        for header in ("cstdint", "array", "string.h", "stdint.h"):
            self.assertEqual(layering.check_include("lib/motion/src/A.cpp", 1, header), [], header)

    def test_the_generated_build_id_header_passes(self):
        self.assertEqual(
            layering.check_include("lib/core/include/vertex/core/BuildId.hpp", 1, "vertex_build_id.h", True),
            [],
        )

    def test_forbidden_standard_headers_get_the_language_subset_message(self):
        for header in ("vector", "string", "functional"):
            problems = layering.check_include("lib/motion/src/A.cpp", 1, header)
            self.assertEqual(len(problems), 1, header)
            self.assertIn("forbidden by the language subset", problems[0])

    def test_the_two_standard_sets_do_not_overlap(self):
        self.assertFalse(layering.ALLOWED_STD_HEADERS & layering.FORBIDDEN_STD_HEADERS)

    def test_a_quoted_private_header_of_the_same_layer_passes(self):
        exists = exists_in("lib/motion/src/SolverDetail.hpp")
        self.assertEqual(
            layering.check_include(
                "lib/motion/src/Solver.cpp", 1, "SolverDetail.hpp", quoted=True, exists=exists
            ),
            [],
        )

    def test_the_same_name_in_angle_brackets_is_reported(self):
        exists = exists_in("lib/motion/src/SolverDetail.hpp")
        problems = layering.check_include(
            "lib/motion/src/Solver.cpp", 1, "SolverDetail.hpp", quoted=False, exists=exists
        )
        self.assertEqual(len(problems), 1)
        self.assertIn("not on the allowlist", problems[0])

    def test_a_quoted_header_that_does_not_exist_is_reported(self):
        problems = layering.check_include(
            "lib/motion/src/Solver.cpp", 1, "Missing.hpp", quoted=True, exists=exists_in()
        )
        self.assertEqual(len(problems), 1)

    def test_a_quoted_path_that_escapes_the_layer_is_reported(self):
        exists = exists_in("lib/motion/src/X.hpp")
        problems = layering.check_include(
            "lib/thermal/src/A.cpp", 1, "../../motion/src/X.hpp", quoted=True, exists=exists
        )
        self.assertEqual(len(problems), 1)

    def test_a_quoted_relative_path_inside_the_layer_passes(self):
        exists = exists_in("lib/motion/src/detail/X.hpp")
        self.assertEqual(
            layering.check_include(
                "lib/motion/src/A.cpp", 1, "detail/X.hpp", quoted=True, exists=exists
            ),
            [],
        )

    def test_a_quoted_project_include_still_obeys_the_ranks(self):
        problems = layering.check_include(
            "lib/motion/src/A.cpp", 1, "vertex/web/Routes.hpp", quoted=True
        )
        self.assertEqual(len(problems), 1)
        self.assertIn("upward dependency", problems[0])

    def test_third_party_headers_are_free_in_a_platform_directory(self):
        self.assertEqual(
            layering.check_include("targets/esp32s3/platform/Net.cpp", 1, "lwip/sockets.h"), []
        )

    def test_outside_layers_the_denylist_alone_applies(self):
        self.assertEqual(layering.check_include("test/test_x.cpp", 1, "lwip/sockets.h"), [])
        self.assertEqual(layering.check_include("test/test_x.cpp", 1, "vector"), [])
        problems = layering.check_include("test/test_x.cpp", 1, "freertos/FreeRTOS.h")
        self.assertEqual(len(problems), 1)
        self.assertIn("vendor header", problems[0])

    def test_a_vendor_header_in_a_layer_keeps_the_vendor_message_only(self):
        problems = layering.check_include("lib/motion/src/A.cpp", 1, "freertos/FreeRTOS.h")
        self.assertEqual(len(problems), 1)
        self.assertIn("vendor header", problems[0])
        self.assertIn("outside targets/<image>/platform/", problems[0])

    def test_include_regex_carries_the_delimiter(self):
        self.assertEqual(layering.INCLUDE_RE.match('#include "A.hpp"').groups(), ('"', "A.hpp"))
        self.assertEqual(layering.INCLUDE_RE.match("#include <cmath>").groups(), ("<", "cmath"))


AGREEING_INI = """
[platformio]
default_envs = native

[env]
extra_scripts =
    pre:tools/pio_language_subset.py

[env:native]
platform = native

[env:native-test]
platform = native

[env:esp32s3]
platform   = espressif32
lib_ignore = toolhead

[env:stm32g0]
platform   = ststm32
lib_ignore = motion, gcode, storage, app, web
"""


class LibIgnore(unittest.TestCase):
    def test_an_agreeing_file_is_clean(self):
        self.assertEqual(layering.lib_ignore_problems(AGREEING_INI), [])

    def test_a_layer_the_image_does_not_list_but_the_build_compiles_is_reported(self):
        ini = AGREEING_INI.replace("motion, gcode, storage, app, web", "gcode, storage, app, web")
        problems = layering.lib_ignore_problems(ini)
        self.assertEqual(len(problems), 1)
        self.assertIn("stm32g0", problems[0])
        self.assertIn("motion/", problems[0])
        self.assertIn("leaves out", problems[0])

    def test_a_layer_the_table_includes_but_the_build_ignores_is_reported(self):
        ini = AGREEING_INI.replace("lib_ignore = toolhead", "lib_ignore = toolhead, app")
        problems = layering.lib_ignore_problems(ini)
        self.assertEqual(len(problems), 1)
        self.assertIn("ignores app/", problems[0])

    def test_a_missing_lib_ignore_is_reported(self):
        ini = AGREEING_INI.replace("lib_ignore = toolhead\n", "")
        problems = layering.lib_ignore_problems(ini)
        self.assertEqual(len(problems), 1)
        self.assertIn("toolhead/", problems[0])

    def test_multiline_lib_ignore_is_read(self):
        ini = AGREEING_INI.replace(
            "lib_ignore = motion, gcode, storage, app, web",
            "lib_ignore =\n    motion\n    gcode\n    storage\n    app\n    web",
        )
        self.assertEqual(layering.lib_ignore_problems(ini), [])

    def test_a_host_environment_that_ignores_a_layer_is_reported(self):
        ini = AGREEING_INI.replace("[env:native]\nplatform = native", "[env:native]\nplatform = native\nlib_ignore = web")
        problems = layering.lib_ignore_problems(ini)
        self.assertEqual(len(problems), 1)
        self.assertIn("host compiles every layer", problems[0])

    def test_an_image_without_an_environment_is_reported(self):
        ini = AGREEING_INI.split("[env:stm32g0]")[0]
        problems = layering.lib_ignore_problems(ini)
        self.assertEqual(len(problems), 1)
        self.assertIn("[env:stm32g0]", problems[0])

    def test_comments_and_interpolation_do_not_break_parsing(self):
        ini = AGREEING_INI + "\n; a comment\n[env:extra]\nbuild_flags = -DX=${platformio.src_dir}\n"
        self.assertEqual(layering.lib_ignore_problems(ini), [])


if __name__ == "__main__":
    unittest.main()
