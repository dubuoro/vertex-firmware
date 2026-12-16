"""Tests for the check that the toolhead application writes no flash."""

import unittest

import check_toolhead_flash


def problems(source: str):
    return check_toolhead_flash.flash_write_problems(source.split("\n"))


class FlashWriteProblems(unittest.TestCase):
    def test_a_hal_program_erase_or_unlock_is_reported_with_its_line(self):
        self.assertEqual([n for n, _ in problems("int a;\nHAL_FLASH_Program(t, a, d);")], [2])
        self.assertEqual(len(problems("HAL_FLASHEx_Erase(&e, &page_error);")), 1)
        self.assertEqual(len(problems("HAL_FLASH_Unlock();")), 1)
        self.assertEqual(len(problems("HAL_FLASH_OB_Unlock();")), 1)

    def test_a_write_to_the_flash_controller_registers_is_reported(self):
        for register in ("CR", "KEYR", "OPTKEYR"):
            self.assertEqual(len(problems(f"FLASH->{register} |= 1;")), 1, register)

    def test_reading_the_status_or_setting_the_latency_is_not_a_write(self):
        self.assertEqual(problems("auto s = FLASH->SR;"), [])
        self.assertEqual(problems("HAL_RCC_ClockConfig(&c, FLASH_LATENCY_2);"), [])
        self.assertEqual(problems("__HAL_FLASH_SET_LATENCY(FLASH_LATENCY_2);"), [])

    def test_comment_string_and_longer_identifier_are_not_reported(self):
        self.assertEqual(problems("// HAL_FLASH_Program is not used\nauto* s = \"FLASH->CR\";"), [])
        self.assertEqual(problems("int MY_HAL_FLASH_Program_count = 0;"), [])


if __name__ == "__main__":
    unittest.main()
