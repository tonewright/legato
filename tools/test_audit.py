# SPDX-FileCopyrightText: 2026 stringwright
# SPDX-License-Identifier: GPL-3.0-or-later

import unittest

from api_surface import comparable, declarations, header_pairs


class Audit(unittest.TestCase):
    def test_shader_exports(self):
        pair = '("spring.hlsli", include_str!("../shaders/spring.hlsli"))'
        for form in (pair, pair.replace("(", "(\n    ").replace("))", "),\n)")):
            self.assertEqual(header_pairs(form), [("spring.hlsli", "spring.hlsli")])

    def test_error_traits_survive_wrapping_and_detect_removal(self):
        one = "impl_error!(FrameError, soft::driven::ConfigError);"
        wrapped = "impl_error!(\n    FrameError,\n    soft::driven::ConfigError\n);"
        self.assertEqual(list(declarations(wrapped)), [one])
        self.assertEqual(list(declarations(one)), [one])
        self.assertNotEqual(list(declarations(wrapped.replace("    FrameError,\n", ""))), [one])
        with self.assertRaises(ValueError):
            list(declarations("impl_error!(\n    FrameError,"))

    def test_wrapped_declarations(self):
        def surface(source):
            return comparable("\n".join(declarations(source)))
        one = "pub fn f(x: u32) -> (f64,) {"
        wrapped = "pub fn f(\n    x: u32,\n) -> (f64,) {"
        self.assertEqual(surface(one), surface(wrapped))
        for changed in [one.replace("u32", "u64"), one.replace("f64,", "f64")]:
            self.assertNotEqual(surface(one), surface(changed))
        self.assertEqual(comparable("A { x: u32 }"), comparable("A { x: u32, }"))


if __name__ == "__main__":
    unittest.main()
