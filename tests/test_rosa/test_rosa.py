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

import unittest
from typing import List

from langchain_core.language_models.fake_chat_models import FakeMessagesListChatModel
from langchain_core.messages import AIMessage, BaseMessage, ToolMessage
from pydantic import Field

from rosa import ROSA


class ToolCallingFakeChatModel(FakeMessagesListChatModel):
    """Replays fixed responses, accepts tools and records the messages it receives."""

    received: List[List[BaseMessage]] = Field(default_factory=list)

    def bind_tools(self, tools, **kwargs):
        return self

    def _generate(self, messages, stop=None, run_manager=None, **kwargs):
        self.received.append(list(messages))
        return super()._generate(messages, stop=stop, run_manager=run_manager, **kwargs)


class TestROSAAgent(unittest.TestCase):
    def test_invoke_runs_tool_and_returns_final_answer(self):
        llm = ToolCallingFakeChatModel(
            responses=[
                AIMessage(
                    content="",
                    tool_calls=[
                        {
                            "name": "add_all",
                            "args": {"numbers": [1, 2, 3]},
                            "id": "call_1",
                        }
                    ],
                ),
                AIMessage(content="1 + 2 + 3 = 6"),
            ]
        )
        agent = ROSA(ros_version=2, llm=llm, streaming=False)

        self.assertEqual(agent.invoke("What is 1 + 2 + 3?"), "1 + 2 + 3 = 6")

        # The second model call must include the result of the add_all tool.
        self.assertEqual(len(llm.received), 2)
        tool_messages = [m for m in llm.received[1] if isinstance(m, ToolMessage)]
        self.assertEqual(len(tool_messages), 1)
        self.assertEqual(float(tool_messages[0].content), 6.0)


if __name__ == "__main__":
    unittest.main()
