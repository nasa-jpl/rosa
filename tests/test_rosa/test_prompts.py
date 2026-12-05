#  Copyright (c) 2024. Jet Propulsion Laboratory. All rights reserved.
#
#  Licensed under the Apache License, Version 2.0 (the "License");
#  you may not use this file except in compliance with the License.
#  You may obtain a copy of the License at
#
#  https://www.apache.org/licenses/LICENSE-2.0
#
#  Unless required by applicable law or agreed to in writing, software
#  distributed under the License is distributed on an "AS IS" BASIS,
#  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
#  See the License for the specific language governing permissions and
#  limitations under the License.

import copy
import unittest

from src.rosa.prompts import RobotSystemPrompts, system_prompts
from src.rosa.rosa import ROSA


class TestPromptIsolation(unittest.TestCase):
    """Regression tests for issue #101 - robot-specific prompt isolation.

    ROSA._get_prompts() previously aliased the module-level `system_prompts`
    list (`prompts = system_prompts`) and then appended the robot-specific
    message to it. That mutated the shared default, so multiple Agents created
    in one process accumulated each other's robot prompts - one robot could
    inherit another's identity and constraints. These tests prove the defaults
    stay immutable and that separate Agents do not share robot prompts.
    """

    def setUp(self):
        # Capture a pristine copy so we can both compare against it and restore
        # the module-level list after each test, leaving it exactly as found.
        self._pristine = copy.deepcopy(system_prompts)

    def tearDown(self):
        # Restore in place so a regression (mutation) cannot leak between tests.
        system_prompts[:] = self._pristine

    def _make_agent(self):
        """Build a ROSA instance without running __init__.

        __init__ requires a live LLM and ROS tooling. We only exercise
        _get_prompts, which reads just these two private attributes, so we set
        them directly and leave the rest of construction out. This keeps the
        test a true exercise of the isolation behavior rather than a proxy.
        """
        agent = ROSA.__new__(ROSA)
        agent._ROSA__memory_key = "chat_history"
        agent._ROSA__scratchpad = "agent_scratchpad"
        return agent

    @staticmethod
    def _static_text(template):
        """Concatenate every static message template in a ChatPromptTemplate.

        Robot prompts are rendered into system messages, so their text shows up
        here; MessagesPlaceholder entries have no static template and are skipped.
        """
        parts = []
        for message in template.messages:
            prompt = getattr(message, "prompt", None)
            text = getattr(prompt, "template", None)
            if isinstance(text, str):
                parts.append(text)
        return "\n".join(parts)

    def test_does_not_mutate_module_level_system_prompts(self):
        agent = self._make_agent()
        agent._get_prompts(RobotSystemPrompts(embodiment_and_persona="I am robot A"))

        self.assertEqual(
            system_prompts,
            self._pristine,
            "module-level system_prompts was mutated by _get_prompts (issue #101)",
        )
        self.assertEqual(
            len(system_prompts),
            len(self._pristine),
            "system_prompts grew by the robot-specific message (issue #101)",
        )

    def test_separate_agents_do_not_share_robot_prompts(self):
        agent_a = self._make_agent()
        agent_b = self._make_agent()

        prompts_a = RobotSystemPrompts(
            embodiment_and_persona="I am robot A, the first robot"
        )
        prompts_b = RobotSystemPrompts(
            embodiment_and_persona="I am robot B, the second robot"
        )

        template_a = agent_a._get_prompts(prompts_a)
        template_b = agent_b._get_prompts(prompts_b)

        text_a = self._static_text(template_a)
        text_b = self._static_text(template_b)

        # Each Agent carries only its own robot prompt.
        self.assertIn("I am robot A", text_a)
        self.assertIn("I am robot B", text_b)

        # The second Agent must NOT have inherited the first Agent's prompt.
        self.assertNotIn(
            "I am robot A",
            text_b,
            "robot B inherited robot A's prompt - shared mutable default (issue #101)",
        )

    def test_no_robot_prompts_leaves_defaults_unchanged(self):
        agent = self._make_agent()
        template = agent._get_prompts(None)

        # Every default system prompt is present, and nothing robot-specific leaked.
        text = self._static_text(template)
        for _, body in self._pristine:
            self.assertIn(body, text)
        self.assertNotIn("Begin Robot-specific System Prompts", text)
        self.assertEqual(system_prompts, self._pristine)


if __name__ == "__main__":
    unittest.main()
