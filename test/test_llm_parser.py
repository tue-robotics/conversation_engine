import unittest

import mock

from action_server import TaskOutcome

from conversation_engine import ConversationEngine, ConversationState
from conversation_engine import engine as engine_module

GRAMMAR = "T -> yes | no"


class FakePlan(object):
    def __init__(self, status, reply, recipe=None, assessment=""):
        self.status = status
        self.reply = reply
        self.assessment = assessment
        self.recipe = recipe or {"actions": []}
        self.answer = {"status": status, "reply": reply,
                       "steps": [{"action": a["action"]} for a in self.recipe["actions"]]}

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
        self.histories = []  # what happened, per request: list of ExecutedTask
        self.memories = []  # the earlier commands, per request: list of RememberedCommand

    def plan(self, command, follow_ups=(), history=(), memory=(), anchors=None):
        self.requests.append((command, list(follow_ups)))
        self.histories.append(list(history))
        self.memories.append(list(memory))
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
    def test_llm_parser_is_the_default(self):
        planner = mock.Mock()
        with mock.patch.object(ConversationEngine, "_create_llm_planner", return_value=planner):
            engine = ConversationEngine(mock.Mock(), GRAMMAR, "T")
        self.assertIs(planner, engine._llm_planner)

    def test_ner_parser_never_calls_a_planner(self):
        class NerEngine(ConversationEngine):
            said = []

            def _say_to_user(self, message):
                self.said.append(message)

        client = mock.Mock()
        engine = NerEngine(client, GRAMMAR, "T", give_examples=False, parser="ner")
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


# Replanning (increment 3e): a failed task of the language model's plan is planned again with what happened

from action_server_msgs.msg import EntityRef, Holding, StepOutcome  # noqa: E402

PICK_UP_APPLE = {"action": "pick-up", "object": {"type": "apple"}, "source-location": {"id": "dinner_table"}}
PLACE_APPLE = {"action": "place", "object": {"type": "apple"}, "target-location": {"id": "cabinet"}}
ASK_FOR_HELP = {"action": "ask-for-help", "sentence": "Could you put the apple on the cabinet?"}


def step(action, reason=""):
    """The outcome of a step: succeeded when no reason is given"""
    return StepOutcome(action=action, succeeded=not reason, reason=reason)


def failed(*outcomes, configuration=False, held=()):
    """A task that failed, with the outcomes of its steps"""
    result = TaskOutcome.RESULT_TASK_CONFIGURATION_FAILED if configuration else TaskOutcome.RESULT_TASK_EXECUTION_FAILED
    return TaskOutcome(result, [], outcomes=list(outcomes),
                       held=[Holding(arm="arm_center", entity=EntityRef(id=h, type=h)) for h in held])


def succeeded():
    return TaskOutcome(TaskOutcome.RESULT_SUCCEEDED, ["Done."])


class ReplanningTests(unittest.TestCase):
    def test_a_failed_task_is_told_and_planned_again_with_what_happened(self):
        planner = FakePlanner(ok("I will get the apple.", PICK_UP_APPLE), ok("I will try once more.", PICK_UP_APPLE))
        engine = Engine(planner)
        engine.user_to_robot_text("get the apple")

        engine._done_cb(failed(step("find"), step("pick-up", "grasp_failed")))

        self.assertEqual(2, len(engine.sent_recipes()))
        self.assertEqual([["find", "pick-up"]], [[o.action for o in t.outcomes] for t in planner.histories[1]])
        # first the honest report of the failure, then what HERO tries now
        report = "I could not grasp it. I am not holding anything."
        self.assertLess(engine.said.index(report), engine.said.index("I will try once more."))
        self.assertEqual(ConversationState.WAIT_FOR_ROBOT, engine.state)

        engine._done_cb(succeeded())
        self.assertEqual(ConversationState.IDLE, engine.state)

    def test_the_assessment_of_a_replan_is_logged(self):
        replan = ok("I will look in the closet.", PICK_UP_APPLE)
        replan.assessment = "The apple was not on the cabinet; apples are also kept in the closet."
        engine = Engine(FakePlanner(ok("I will get the apple.", PICK_UP_APPLE), replan))
        engine.user_to_robot_text("get the apple")
        with mock.patch("conversation_engine.engine.rospy.loginfo") as loginfo:
            engine._done_cb(failed(step("find", "not_found")))
        self.assertIn(mock.call("Assessment: " + replan.assessment), loginfo.call_args_list)

    def test_a_full_gripper_refused_at_set_up_is_planned_again(self):
        planner = FakePlanner(ok("I will get the apple.", PICK_UP_APPLE),
                              ok("I will put the coke away first.", PLACE_APPLE, PICK_UP_APPLE))
        engine = Engine(planner)
        engine.user_to_robot_text("get the apple")
        engine._done_cb(failed(step("pick-up", "gripper_full"), configuration=True, held=["coke"]))
        self.assertEqual(["coke"], [h.entity.type for h in planner.histories[1][-1].held])
        self.assertEqual(2, len(engine.sent_recipes()))

    def test_a_find_that_could_not_look_is_planned_again(self):
        """37t: the planner looks once more at the places that failed"""
        planner = FakePlanner(ok("I will get the apple.", PICK_UP_APPLE), ok("Once more.", PICK_UP_APPLE))
        engine = Engine(planner)
        engine.user_to_robot_text("get the apple")
        engine._done_cb(failed(step("find", "perception_failed")))
        self.assertEqual(2, len(planner.requests))

    def test_no_replan_after_a_cancel_a_crash_or_something_not_possible(self):
        for reason in ("cancelled", "crashed", "not_possible"):
            planner = FakePlanner(ok("I will get the apple.", PICK_UP_APPLE))
            engine = Engine(planner)
            engine.user_to_robot_text("get the apple")
            engine._done_cb(failed(step("pick-up", reason)))
            self.assertEqual(1, len(planner.requests), reason)
            self.assertEqual(ConversationState.IDLE, engine.state, reason)

    def test_after_the_same_failure_twice_the_planner_is_asked_once_more(self):
        """35i: so that it can ask for help or choose another way; its instructions forbid that way a third time"""
        planner = FakePlanner(ok("I will get the apple.", PICK_UP_APPLE), ok("Once more.", PICK_UP_APPLE),
                              ok("I will ask for help.", ASK_FOR_HELP, PICK_UP_APPLE))
        engine = Engine(planner)
        engine.user_to_robot_text("get the apple")
        engine._done_cb(failed(step("pick-up", "grasp_failed")))
        engine._done_cb(failed(step("pick-up", "grasp_failed")))  # the same step fails the same way
        self.assertEqual(3, len(planner.requests))
        self.assertEqual(ConversationState.WAIT_FOR_ROBOT, engine.state)

    def test_the_same_failure_three_times_in_a_row_ends_the_command(self):
        planner = FakePlanner(ok("I will get the apple.", PICK_UP_APPLE), ok("Once more.", PICK_UP_APPLE),
                              ok("Again.", PICK_UP_APPLE))
        engine = Engine(planner)
        engine.user_to_robot_text("get the apple")
        engine._done_cb(failed(step("find"), step("pick-up", "grasp_failed")))  # progress: the find succeeded
        engine._done_cb(failed(step("pick-up", "grasp_failed")))
        engine._done_cb(failed(step("pick-up", "grasp_failed")))
        self.assertEqual(3, len(planner.requests))
        self.assertEqual(ConversationState.IDLE, engine.state)

    def test_a_help_request_that_succeeds_is_progress(self):
        planner = FakePlanner(ok("I will get the apple.", PICK_UP_APPLE), ok("Once more.", PICK_UP_APPLE),
                              ok("I will ask for help.", ASK_FOR_HELP, PICK_UP_APPLE), ok("Last try.", PICK_UP_APPLE))
        engine = Engine(planner)
        engine.user_to_robot_text("get the apple")
        engine._done_cb(failed(step("pick-up", "grasp_failed")))
        engine._done_cb(failed(step("pick-up", "grasp_failed")))
        engine._done_cb(failed(step("ask-for-help"), step("pick-up", "not_found")))  # helped, then not found
        self.assertEqual(4, len(planner.requests))

    def test_two_replans_without_progress_at_most(self):
        planner = FakePlanner(*[ok("Trying.", PICK_UP_APPLE)] * 4)
        engine = Engine(planner)
        engine.user_to_robot_text("get the apple")
        engine._done_cb(failed(step("find", "not_found")))
        engine._done_cb(failed(step("find", "unreachable")))
        engine._done_cb(failed(step("find", "timeout")))  # a third failure without any step succeeding
        self.assertEqual(3, len(planner.requests))
        self.assertEqual(ConversationState.IDLE, engine.state)

    def test_progress_starts_the_count_again_but_five_replans_is_the_limit(self):
        planner = FakePlanner(*[ok("Trying.", PICK_UP_APPLE)] * 8)
        engine = Engine(planner)
        engine.user_to_robot_text("get the apple")
        for attempt in range(engine_module.MAX_REPLANS_PER_COMMAND + 1):
            # every task gets a step further, and fails for another reason than the one before
            engine._done_cb(failed(step("find"), step("pick-up", ("grasp_failed", "timeout")[attempt % 2])))
        self.assertEqual(engine_module.MAX_REPLANS_PER_COMMAND + 1, len(planner.requests))
        self.assertEqual(ConversationState.IDLE, engine.state)

    def test_a_question_while_replanning_is_not_a_replan_and_keeps_what_happened(self):
        planner = FakePlanner(ok("I will get the apple.", PICK_UP_APPLE),
                              FakePlan("needs_clarification", "Where else should I look?"),
                              ok("I will look in the cabinet.", PICK_UP_APPLE))
        engine = Engine(planner)
        engine.user_to_robot_text("get the apple")
        engine._done_cb(failed(step("find", "not_found")))
        self.assertEqual(ConversationState.WAIT_FOR_USER, engine.state)
        engine.user_to_robot_text("in the cabinet")
        self.assertEqual(1, len(planner.histories[2]))  # what happened is still told with the answer
        self.assertEqual(1, engine._replans)
        self.assertEqual(ConversationState.WAIT_FOR_ROBOT, engine.state)

    def test_unsupported_after_a_failure_ends_the_command_with_the_reason(self):
        planner = FakePlanner(ok("I will get the apple.", PICK_UP_APPLE),
                              FakePlan("unsupported", "I cannot find an apple anywhere."))
        engine = Engine(planner)
        engine.user_to_robot_text("get the apple")
        engine._done_cb(failed(step("find", "not_found")))
        self.assertIn("I cannot find an apple anywhere.", engine.said)
        self.assertEqual(ConversationState.IDLE, engine.state)

    def test_a_new_command_starts_without_the_previous_ones_history(self):
        planner = FakePlanner(ok("I will get the apple.", PICK_UP_APPLE), FakePlan("unsupported", "No."),
                              ok("I will get the apple.", PICK_UP_APPLE))
        engine = Engine(planner)
        engine.user_to_robot_text("get the apple")
        engine._done_cb(failed(step("find", "not_found")))
        engine.user_to_robot_text("get the apple")
        self.assertEqual([], planner.histories[2])


class MemoryTests(unittest.TestCase):
    """Memory across commands (LLM_PLANNING_DISCUSSION.md 5d, 3f): what is kept, told to the planner and forgotten"""

    def test_a_finished_command_is_told_with_the_next_one(self):
        planner = FakePlanner(ok("I will get the apple.", PICK_UP_APPLE),
                              FakePlan("unsupported", "I found no apple."),  # the replan gives up
                              ok("I will get a banana.", PICK_UP_APPLE))
        engine = Engine(planner)
        engine.user_to_robot_text("get the apple")
        engine._done_cb(failed(step("find", "not_found")))
        engine.user_to_robot_text("a banana then")

        self.assertEqual([], planner.memories[0])
        remembered = planner.memories[-1]
        self.assertEqual(["get the apple"], [r.command for r in remembered])
        self.assertEqual([{"action": "pick-up"}], remembered[0].steps)
        self.assertEqual(["find"], [o.action for o in remembered[0].outcomes])
        self.assertEqual('failed (not_found); then: "I found no apple."', remembered[0].result)

    def test_a_command_the_robot_cannot_do_is_remembered_with_its_reply(self):
        planner = FakePlanner(FakePlan("unsupported", "I do not know a stapler."), ok("I will get the sponge.", NAVIGATE))
        engine = Engine(planner)
        engine.user_to_robot_text("bring me the stapler")
        engine.user_to_robot_text("then the sponge")
        remembered = planner.memories[-1][0]
        self.assertEqual(([], [], None, 'not done: "I do not know a stapler."'),
                         (remembered.steps, remembered.outcomes, remembered.held, remembered.result))

    def test_a_command_of_the_ner_parser_is_remembered_without_steps(self):
        planner = FakePlanner(RuntimeError("no network"), ok("I will go.", NAVIGATE))
        engine = Engine(planner)
        with mock.patch.object(engine_module, "NERParser") as ner:
            ner.fromstring.return_value.parse.return_value = {"actions": [NAVIGATE]}
            engine.user_to_robot_text("go to the kitchen")
        engine._done_cb(succeeded())
        engine.user_to_robot_text("go back")
        remembered = planner.memories[-1][0]
        self.assertEqual((None, "succeeded"), (remembered.steps, remembered.result))

    def test_the_last_five_commands_are_kept(self):
        planner = FakePlanner(*[FakePlan("unsupported", "No.") for _ in range(7)])
        engine = Engine(planner)
        for number in range(7):
            engine.user_to_robot_text("command {}".format(number))
        self.assertEqual(["command {}".format(n) for n in range(1, 6)], [r.command for r in planner.memories[-1]])

    def test_a_long_pause_starts_without_memory(self):
        planner = FakePlanner(FakePlan("unsupported", "No."), FakePlan("unsupported", "No."))
        engine = Engine(planner)
        with mock.patch.object(engine_module.time, "time", return_value=1000.0):
            engine.user_to_robot_text("first")
        with mock.patch.object(engine_module.time, "time", return_value=1000.0 + engine_module.MEMORY_TIMEOUT + 1):
            engine.user_to_robot_text("much later")
        self.assertEqual([], planner.memories[-1])

    def test_forget_that_and_forget_everything(self):
        planner = FakePlanner(*[FakePlan("unsupported", "No.") for _ in range(3)])
        engine = Engine(planner)
        engine.user_to_robot_text("first")
        engine.user_to_robot_text("second")
        engine.user_to_robot_text("Forget that!")
        self.assertEqual(["first"], [r.command for r in engine._memory])
        self.assertIn("I forgot: second.", engine.said)
        engine.user_to_robot_text("forget everything")
        engine.user_to_robot_text("third")
        self.assertEqual([], planner.memories[-1])
        self.assertEqual(3, len(planner.requests))  # forgetting is not planned

    def test_after_forgetting_the_engine_listens_for_the_next_command(self):
        engine = Engine(FakePlanner(FakePlan("unsupported", "No.")))
        engine.user_to_robot_text("first")
        with mock.patch.object(engine, "_start_wait_for_command") as wait:
            engine.user_to_robot_text("forget everything")
        wait.assert_called_once_with(GRAMMAR, "T")

    def test_only_the_last_try_of_a_replanned_command_is_kept(self):
        planner = FakePlanner(ok("I will get the apple.", PICK_UP_APPLE),
                              ok("I will put it away first.", PLACE_APPLE, PICK_UP_APPLE),
                              ok("Next.", NAVIGATE))
        engine = Engine(planner)
        engine.user_to_robot_text("get the apple")
        engine._done_cb(failed(step("pick-up", "grasp_failed")))
        engine._done_cb(succeeded())
        engine.user_to_robot_text("next")
        remembered = planner.memories[-1][0]
        self.assertEqual(([{"action": "place"}, {"action": "pick-up"}], "succeeded"),
                         (remembered.steps, remembered.result))

    def test_a_question_of_the_action_server_is_not_a_task_that_ran(self):
        planner = FakePlanner(ok("I will go.", NAVIGATE), FakePlan("unsupported", "No."), ok("Next.", NAVIGATE))
        engine = Engine(planner)
        engine.user_to_robot_text("go somewhere")
        engine._done_cb(TaskOutcome(TaskOutcome.RESULT_MISSING_INFORMATION, ["Where?"], missing_field="actions[0]"))
        engine.user_to_robot_text("never mind")
        engine.user_to_robot_text("next")
        self.assertEqual('not done: "No."', planner.memories[-1][0].result)


class AnchorTests(unittest.TestCase):
    """Anchors (3f-3): the model is told apple-1, never the world model's id, and can name it in the next command"""

    def test_objects_are_told_by_their_anchors_in_memory_and_replans(self):
        planner = FakePlanner(ok("I will get the apple.", PICK_UP_APPLE), FakePlan("unsupported", "I give up."),
                              ok("Next.", NAVIGATE))
        engine = Engine(planner)
        engine.user_to_robot_text("get the apple")
        found = StepOutcome(action="find", step=1, succeeded=True, entities=[EntityRef(id="4235abc", type="apple")])
        grasp = StepOutcome(action="pick-up", step=1, succeeded=False, reason="grasp_failed",
                            entities=[EntityRef(id="4235abc", type="apple")])
        engine._done_cb(failed(found, grasp))
        self.assertEqual(["apple-1"], [e.id for e in planner.histories[1][0].outcomes[0].entities])
        engine.user_to_robot_text("try that apple again")
        self.assertEqual(["apple-1"], [e.id for e in planner.memories[-1][0].outcomes[0].entities])
        self.assertEqual(("4235abc", "apple"), engine._anchors.resolve("apple-1")[:2])

    def test_an_anchor_leaves_with_the_last_command_that_mentions_it(self):
        planner = FakePlanner(*[ok("I will get it.", PICK_UP_APPLE)] + [FakePlan("unsupported", "No.")] * 6)
        engine = Engine(planner)
        engine.user_to_robot_text("get the apple")
        engine._done_cb(failed(StepOutcome(action="find", step=1, succeeded=True,
                                           entities=[EntityRef(id="4235abc", type="apple")]),
                               StepOutcome(action="pick-up", step=1, succeeded=False, reason="not_possible")))
        self.assertEqual(["apple-1"], engine._anchors.names)
        for number in range(engine_module.MEMORY_SIZE):
            engine.user_to_robot_text("command {}".format(number))
        self.assertEqual([], engine._anchors.names)

    def test_forget_everything_forgets_the_anchors(self):
        planner = FakePlanner(ok("I will get it.", PICK_UP_APPLE))
        engine = Engine(planner)
        engine.user_to_robot_text("get the apple")
        engine._done_cb(failed(StepOutcome(action="find", step=1, succeeded=True,
                                           entities=[EntityRef(id="4235abc", type="apple")]),
                               StepOutcome(action="pick-up", step=1, succeeded=False, reason="not_possible")))
        engine.user_to_robot_text("forget everything")
        self.assertEqual([], engine._anchors.names)
