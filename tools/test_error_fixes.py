"""Error fixes that once told the user something the product cannot do:
python3 -m unittest tools/test_error_fixes.py"""

import json
import os
import unittest

ERRORS = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "errors", "errors.json")


class ErrorFixesTest(unittest.TestCase):
    def test_lan_not_paired_web_fix_does_not_send_the_user_to_the_settings_tab(self):
        """A browser has no client key to pair: the pod's Settings tab only lists and removes computers."""
        with open(ERRORS, encoding="utf-8") as f:
            web = json.load(f)["codes"]["BP0081"]["fix"]["web"]
        self.assertNotIn("Settings", web)
        self.assertIn("USB-C", web)
        self.assertIn("benchpod setup", web)


if __name__ == "__main__":
    unittest.main()
