import unittest

import mock

from action_server import TaskOutcome

from conversation_engine import ConversationEngine, ConversationState
from conversation_engine import engine as engine_module

GRAMMAR = "T -> yes | no"


class FakePlan(object):
    def __init__(self, status, reply, recipe=None):
        self.status = status
        self.reply = reply
        self.recipe = recipe or {"actions": []}

    @property
    def ok(self):
        return self.status == "ok"


def ok(reply, *actions):
    return FakePlan("ok", reply, {"actions": list(actions)})


class FakePlanner(object):
    """Gives prepared plans, or raises prepared errors, and records what it was asked"""
    def __init__(self, *plans):
        self._plans = list(plans)
        self.requests = []

    def plan(self, command, follow_ups=()):
        self.requests.append((command, list(follow_ups)))
        plan = self._plans.pop(0)
        if isinstance(plan, Exception):
            raise plan
        return plan


class Engine(ConversationEngine):
    """The engine with the llm parser, an action client that records, and a user who reads what the robot says"""
    def __init__(self, planner, **kwargs):
        self.client = mock.Mock()
        self.said = []
        super(Engine, self).__init__(self.client, GRAMMAR, "T", give_examples=False, parser="llm",
                                     llm_planner=planner, **kwargs)

    def _say_to_user(self, message):
        self.said.append(message)

    @property
    def state(self):
        return self._state.state

    def sent_recipes(self):
        return [call[0][0] for call in self.client.send_async_task.call_args_list]


NAVIGATE = {"action": "navigate-to", "target-location": {"id": "kitchen", "type": "room"}}
HAND_OVER_COKE = {"action": "hand-over", "object": {"type": "coke"}, "source-location": {"id": "dinner_table"},
                  "target-location": {"type": "person", "id": "operator"}}


class LLMParserTests(unittest.TestCase):
    def test_command_is_planned_confirmed_and_sent(self):
        planner = FakePlanner(ok("I will go to the kitchen.", NAVIGATE))
        engine = Engine(planner)

        engine.user_to_robot_text("Go to the kitchen!")

        self.assertEqual([("go to the kitchen", [])], planner.requests)
        self.assertEqual(["I will go to the kitchen."], engine.said)
        self.assertEqual([str({"actions": [NAVIGATE]})], engine.sent_recipes())
        self.assertEqual(ConversationState.WAIT_FOR_ROBOT, engine.state)

        engine._done_cb(TaskOutcome(TaskOutcome.RESULT_SUCCEEDED, ["I am in the kitchen."]))
        self.assertIn("I am in the kitchen.", engine.said)
        self.assertEqual(ConversationState.IDLE, engine.state)

    def test_what_the_robot_cannot_do_is_explained_and_not_sent(self):
        engine = Engine(FakePlanner(FakePlan("unsupported", "I cannot paint walls.")))

        engine.user_to_robot_text("paint the wall blue")

        self.assertIn("I cannot paint walls.", engine.said)
        self.assertEqual([], engine.sent_recipes())
        self.assertEqual(ConversationState.IDLE, engine.state)

    def test_unclear_command_is_asked_about_and_planned_again_with_the_answer(self):
        planner = FakePlanner(FakePlan("needs_clarification", "Which object would you like me to pick up?"),
                              ok("I will bring you a coke.", HAND_OVER_COKE))
        engine = Engine(planner)

        engine.user_to_robot_text("bring me that")
        self.assertEqual(["Which object would you like me to pick up?"], engine.said)
        self.assertEqual(ConversationState.WAIT_FOR_USER, engine.state)
        self.assertEqual([], engine.sent_recipes())

        engine.user_to_robot_text("the coke")
        self.assertEqual(("bring me that", [("Which object would you like me to pick up?", "the coke")]),
                         planner.requests[1])
        self.assertEqual([str({"actions": [HAND_OVER_COKE]})], engine.sent_recipes())
        self.assertEqual(ConversationState.WAIT_FOR_ROBOT, engine.state)

    def test_question_of_the_action_server_is_answered_through_the_planner(self):
        without_source = dict(HAND_OVER_COKE)
        del without_source["source-location"]
        planner = FakePlanner(ok("I will bring you a coke.", without_source),
                              ok("I will get the coke from the dinner table.", HAND_OVER_COKE))
        engine = Engine(planner)
        engine.user_to_robot_text("bring me a coke")

        question = " Where should I look for the coke?"
        engine._done_cb(TaskOutcome(TaskOutcome.RESULT_MISSING_INFORMATION, [question],
                                    "actions[0].source-location"))
        self.assertIn(question, engine.said)
        self.assertEqual(ConversationState.WAIT_FOR_USER, engine.state)

        engine.user_to_robot_text("on the dinner table")
        self.assertEqual(("bring me a coke", [(question, "on the dinner_table")]), planner.requests[1])
        self.assertEqual(str({"actions": [HAND_OVER_COKE]}), engine.sent_recipes()[-1])
        self.assertEqual(ConversationState.WAIT_FOR_ROBOT, engine.state)

    def test_gives_up_after_too_many_questions(self):
        questions = [FakePlan("needs_clarification", "What do you mean?")] * (engine_module.MAX_FOLLOW_UPS + 1)
        planner = FakePlanner(*questions)
        engine = Engine(planner)

        engine.user_to_robot_text("do the thing")
        for _ in range(engine_module.MAX_FOLLOW_UPS):
            self.assertEqual(ConversationState.WAIT_FOR_USER, engine.state)
            engine.user_to_robot_text("you know")

        self.assertEqual(ConversationState.IDLE, engine.state)
        self.assertEqual(engine_module.MAX_FOLLOW_UPS + 1, len(planner.requests))
        self.assertEqual([], engine.sent_recipes())

    def test_a_new_command_does_not_inherit_the_answers_of_the_previous_one(self):
        planner = FakePlanner(FakePlan("needs_clarification", "Which object?"),
                              FakePlan("unsupported", "I do not know that object."),
                              ok("I will go to the kitchen.", NAVIGATE))
        engine = Engine(planner)
        engine.user_to_robot_text("bring me that")
        engine.user_to_robot_text("the stapler")

        engine.user_to_robot_text("go to the kitchen")
        self.assertEqual(("go to the kitchen", []), planner.requests[2])

    def test_falls_back_to_the_ner_model_when_the_language_model_fails(self):
        engine = Engine(FakePlanner(RuntimeError("no network")))
        with mock.patch.object(engine_module, "NERParser") as ner:
            ner.fromstring.return_value.parse.return_value = {"actions": [NAVIGATE]}
            engine.user_to_robot_text("go to the kitchen")

        ner.fromstring.return_value.parse.assert_called_once_with("T", "go to the kitchen")
        self.assertEqual([str({"actions": [NAVIGATE]})], engine.sent_recipes())
        self.assertEqual(ConversationState.WAIT_FOR_ROBOT, engine.state)

    def test_without_fallback_a_failure_is_told_to_the_user(self):
        engine = Engine(FakePlanner(RuntimeError("no network")), llm_fallback_to_ner=False)
        with mock.patch.object(engine_module, "NERParser") as ner:
            engine.user_to_robot_text("go to the kitchen")

        ner.fromstring.assert_not_called()
        self.assertEqual([], engine.sent_recipes())
        self.assertTrue(any("could not work that out" in sentence for sentence in engine.said))
        self.assertEqual(ConversationState.IDLE, engine.state)

    def test_a_failure_during_a_follow_up_ends_the_conversation(self):
        engine = Engine(FakePlanner(FakePlan("needs_clarification", "Which object?"), RuntimeError("no network")))
        with mock.patch.object(engine_module, "NERParser") as ner:
            engine.user_to_robot_text("bring me that")
            engine.user_to_robot_text("the coke")

        ner.fromstring.assert_not_called()  # the answer alone is not a command the NER model can parse
        self.assertEqual(ConversationState.IDLE, engine.state)


class ParserChoiceTests(unittest.TestCase):
    def test_ner_parser_is_the_default_and_never_calls_a_planner(self):
        class NerEngine(ConversationEngine):
            said = []

            def _say_to_user(self, message):
                self.said.append(message)

        client = mock.Mock()
        engine = NerEngine(client, GRAMMAR, "T", give_examples=False)
        with mock.patch.object(engine_module, "NERParser") as ner:
            ner.fromstring.return_value.parse.return_value = {"actions": [NAVIGATE]}
            engine.user_to_robot_text("go to the kitchen")

        self.assertIsNone(engine._llm_planner)
        client.send_async_task.assert_called_once()

    def test_unknown_parser_is_an_error(self):
        with self.assertRaises(ValueError):
            ConversationEngine(mock.Mock(), GRAMMAR, "T", parser="grammar")

    def test_llm_parser_that_cannot_be_made_becomes_the_ner_parser(self):
        with mock.patch.object(ConversationEngine, "_create_llm_planner", return_value=None):
            engine = ConversationEngine(mock.Mock(), GRAMMAR, "T", parser="llm")
        self.assertIsNone(engine._llm_planner)


if __name__ == "__main__":
    unittest.main()
