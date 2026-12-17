# System
import json
import os
import random
import time
import yaml
from copy import deepcopy

# ROS
import rospy
from std_msgs.msg import String

# TU/e Robotics
from action_server import Client, TaskOutcome
from action_server.outcomes import (GRASP_FAILED, GRIPPER_FULL, NO_ANSWER, NOT_FOUND, PERCEPTION_FAILED, PERSON_LOST,
                                    PLACE_FAILED, TIMEOUT, UNREACHABLE)
from grammar_parser import cfgparser
from ner_model.parser import NERParser

#: The parsers that can turn a command into a task for the action server
PARSER_NER = "ner"  # the BERT model of the ner_model package, with its entity linker
PARSER_LLM = "llm"  # a language model, action_server.llm
PARSERS = (PARSER_NER, PARSER_LLM)
#: The parser when none is chosen: the language model, the NER model its fallback (llm_fallback_to_ner)
DEFAULT_PARSER = PARSER_LLM

#: With the llm parser: how many questions are asked about one command before giving up
MAX_FOLLOW_UPS = 3

# Replanning a command whose task failed (tue_robocup challenge_gpsr/doc/LLM_PLANNING_DISCUSSION.md 5d, increment 3e)
#: The reasons a different plan can help with; not cancelled (the user stopped it), crashed (a bug) or not_possible.
#: perception_failed: one more look at the places that failed (LLM_PLANNING_DISCUSSION.md 37t)
REPLAN_REASONS = (NOT_FOUND, PERCEPTION_FAILED, UNREACHABLE, GRASP_FAILED, PLACE_FAILED, GRIPPER_FULL, PERSON_LOST,
                  NO_ANSWER, TIMEOUT)
#: Replans in a row while no step succeeds; a step that succeeds starts the count again
MAX_REPLANS_WITHOUT_PROGRESS = 2
#: Replans of one command in all
MAX_REPLANS_PER_COMMAND = 5
#: The same step failing for the same reason this many times in a row ends the command. After the second time the
#: planner is asked once more: its instructions forbid that way a third time, so it plans another way, a help request,
#: or gives up (LLM_PLANNING_DISCUSSION.md 5d, decision 35i)
MAX_SAME_FAILURES = 3

# Memory across commands (LLM_PLANNING_DISCUSSION.md 5d, increment 3f; decisions 23 and 34a-34k)
#: How many earlier commands the planner is told
MEMORY_SIZE = 5
#: A command that comes this long (seconds, wall clock) after the last one starts with an empty memory
MEMORY_TIMEOUT = 15 * 60
#: What the user says (after sanitize_text) to forget the last command, or everything
FORGET_LAST = ("forget that", "forget the last command")
FORGET_ALL = ("forget everything", "forget all commands")


def sanitize_text(txt):
    stripped = "".join(c for c in txt if c not in """!.,:'?`~@#$%^&*()+=-/\></*-+""")
    lowered = stripped.lower()

    mapping = {"dining table": "dinner_table",
               "dinner table": "dinner_table",
               "display case": "display_case",
               "storage shelf": "storage_shelf",
               "couch table": "couch_table",
               "tv table": "tv_table",
               "kitchen table": "kitchen_table",
               "kitchen cabinet": "kitchen_cabinet",
               "side table": "side_table",
               "living room": "living_room",
               "dining room": "dining_room",
               "storage table": "storage_table",
               "end table": "end_table",
               "chocolate drink": "chocolate_drink",
               "grape juice": "grape_juice",
               "orange juice": "orange_juice",
               "potato chips": "potato_chips",
               "cleaning stuff": "cleaning_stuff"}

    for key, value in mapping.items():
        lowered = lowered.replace(key, value)

    return lowered


def describe_current_subtask(subtask, prefix=True):
    """
    Make a 'natural' language description of subtask name
    """
    to_verb = {"AnswerQuestion": "answering a question",
               "ArmGoal": "moving my arm",
               "AskForHelp": "asking for help",
               "CountAndTell": "counting",
               "DemoPresentation": "giving a demo",
               "Find": "finding",
               "Follow": "following",
               "Guide": "guiding",
               "GripperGoal": "moving my gripper",
               "HandOver": "handing something over",
               "Inspect": "inspecting",
               "LookAt": "looking",
               "NavigateTo": "navigating",
               "PickUp": "picking up",
               "Place": "placing",
               "ResetWM": "resetting my world model",
               "Say": "speaking",
               "SendPicture": "sending a picture",
               "TellNameOfPerson": "asking a name",
               "TurnTowardSound": "turning towards a sound"}
    description = to_verb.get(subtask, subtask + "ing")

    if prefix:
        description = random.choice(["I'm busy", "I'm"]) + " " + description

    return description


class ConversationState(object):
    """
    Encapsulate all conversation state.
    This makes it impossible to transition to a next state without setting the correct fields

    When a new conversation is started, the ConversationState is IDLE.
    Then the user can initiate the conversation by supplying text, which then initializes the semantics of an action.
    The ConversationEngine then sends this to the action_server and we wait for the robot to execute the action or
    think about why the action cannot be performed yet.
    When calling the action_server, we must indicate that we are waiting for the robot via the the wait_for_robot()
    method.

    In the case of missing info, the robot misses some field from the semantics.
    The ConversationEngine figures out which subtree of the grammar to use to parse the user's eventual input and
    passes this in the wait_for_user() method.
    The missing field can, for example, be a location to do something with.
    This means the grammar should not try to parse the reply to come as a type of drink or as a verb, for example, but
    as a location.
    What rule to parse text with is stored in .target

    The ConversationEngine then says something to the user and waits for the user to reply.
    When this is received, the ConversationEngine reads the grammar target from the ConversationState before it parses
    the replied text for additional info.

    The current semantics are updated using update_semantics() and the action_server is called again with the now
    updated semantics.
    When this happens, the ConversationEngine must call wait_for_robot() again.

    The user can also ask to abort() the conversation to stop.
    """
    IDLE = "IDLE"
    WAIT_FOR_USER = "WAIT_FOR_USER"  # Waiting for info from user
    WAIT_FOR_ROBOT = "WAIT_FOR_ROBOT"  # Waiting for the action server to report success/aborted (missing info or fail)
    ABORTING = "ABORTING"

    def __init__(self):
        rospy.loginfo("New ConversationState")
        self._state = ConversationState.IDLE
        self._target = None
        self._missing_field = None

        self._current_semantics = {}

    @property
    def state(self):
        """
        Part of the conversation we're in
        """
        return self._state

    @property
    def target(self):
        """
        Subtree of the grammar tree to use when parsing text
        """
        return self._target

    @property
    def missing_field(self):
        """
        What field is missing in the current_semantics before the action_server can execute it
        The user must provide useful information to fill this field.
        """
        return self._missing_field

    @property
    def current_semantics(self):
        """
        A dict containing an (incomplete) action description for the action_server
        """
        return deepcopy(self._current_semantics)

    def wait_for_user(self, target, missing_field):
        """
        Indicate that the ConversationEngine is waiting for the user's input.

        This is to wait for additional info, that must be parsed according to target in order to fill some missing field

        :param target: name of the grammar rule to parse the user's reply with
        :type target: str
        :param missing_field: a 'path' indicating where to insert the additional info from the user into the
        current_semantics dictionary
        :type missing_field: str
        """
        rospy.loginfo("ConversationState: {old} -> {new}. Target='{t}', missing_field='{mf}'"
                      .format(old=self._state, new=ConversationState.WAIT_FOR_USER,
                              t=target, mf=missing_field))
        self._state = ConversationState.WAIT_FOR_USER
        self._target = target
        self._missing_field = missing_field

    def wait_for_robot(self):
        """
        Indicate that the ConversationEngine is waiting for the robot to either finish (planning) the action
        """
        rospy.loginfo("ConversationState: {old} -> {new}".format(old=self._state, new=ConversationState.WAIT_FOR_ROBOT))
        self._state = ConversationState.WAIT_FOR_ROBOT
        self._target = None
        self._missing_field = None

    def aborting(self, timeout, timeout_callback):
        """
        Set the state to ABORTING. If the action server hasn't aborted the action after the given timeout,
        call the callback to deal with that

        :param timeout: duration to wait before killing
        :type timeout: rospy.Duration
        :param timeout_callback: callback is called when the aborting takes too long
        :type timeout_callback: (event: rospy.TimerEvent)
        """
        rospy.loginfo("ConversationState: {old} -> {new}".format(old=self._state, new=ConversationState.ABORTING))
        self._state = ConversationState.ABORTING

        rospy.Timer(timeout,
                    timeout_callback,
                    oneshot=True)

    def initialize_semantics(self, semantics):
        """
        Initialize an action description for the action_server. This gets updated as the conversation progresses, via
        update_semantics()
        """

        assert isinstance(semantics, dict), "the action description in 'semantics' must be a dictionary, with an 'action' key"
        assert 'actions' in semantics, "the action description in 'semantics' is missing the 'actions' key"

        self._current_semantics = semantics
        rospy.loginfo("Initialized semantics: {}".format(self._current_semantics))

    def update_semantics(self, semantics, missing_field_path):
        """
        Update the current action description for the action_server

        The semantics will be filled into current_semantics at the missing_field_path

        :param semantics: dictionary with additional info
        :type semantics: dict
        :param missing_field_path: a 'path' indicating where to insert the additional info from the user into the
        current_semantics dictionary
        :type missing_field_path: str
        """

        # I assume semantics is the exact information requested and supposed to go in place of the field indicated by
        # the missing information path

        # fill semantics in existing semantics
        path_list = missing_field_path.split('.')
        action_index = int(path_list[0].strip('actions[').rstrip(']'))
        fields = path_list[1:]

        elem = self._current_semantics['actions'][action_index]
        for field in fields:
            try:
                elem = elem[field]
            except KeyError:
                elem[field] = semantics

        rospy.loginfo("Updated semantics: {}".format(self._current_semantics))
        return


class ConversationEngine(object):
    """
    ConversationEngine provides the bridge between the user and the action_server.

    It accepts text and parses it to a 'semantics' dictionary that the action_server can interpret.

    The action_server then tries to formulate a plan based on the semantics and either:
    - starts execution and succeeds or fails
    - indicates it is missing information.
    In the case of missing information, the action_server indicates what field of information it is missing.

    Based on that, the ConversationEngine must converse with the user to obtain more information.
    There is some logic to determine with grammar rules/target to use to parse the additional information with.

    Once the information is obtained, the semantics of the current conversation state are updated
    and sent to the action_server again, in hope the semantics is now complete enough for execution.

    ConversationEngine is set up as a base class, that leaves the implementation of talking with the user to subclasses.
    Implement
    - _say_to_user to say something to the user
    - user_to_robot_text to accept text from the user
    """

    def __init__(self, action_client, grammar, command_target, give_examples=True, parser=DEFAULT_PARSER,
                 llm_fallback_to_ner=True, llm_planner=None):
        """
        Initialize a new ConversationEngine for the given robot, using some grammar with a command_target.
        Indicate whether to give examples of thins to say to the user via give_examples

        :param action_client: interface to the action server
        :type action_client: Client
        :param grammar: string to initialize a CFGParser with see https://github.com/tue-robotics/grammar_parser/
            The grammar must result in an action description dictionary, like
            {'actions': [{'action': 'hand-over',
                          'object': {'type': 'drink'},
                          'target-location': {'type': 'person', 'id': 'operator'}}]}
        :type grammar: str
        :param command_target: the root of the grammar's parse tree
        :type command_target: str
        :param give_examples: Include examples when talking with the user.
            These are randomly generated from the active part of the grammar
        :type give_examples: bool
        :param parser: what turns a command into a task for the action server: PARSER_NER (the NER model) or
            PARSER_LLM (a language model, see action_server.llm); default DEFAULT_PARSER
        :type parser: str
        :param llm_fallback_to_ner: with the llm parser, parse a command with the NER model when the language model
            cannot be used
        :type llm_fallback_to_ner: bool
        :param llm_planner: with the llm parser, the planner to use; default the one configured for action_server.llm
        :type llm_planner: action_server.llm.LLMPlanner
        """
        if parser not in PARSERS:
            raise ValueError("Unknown parser '{}', choose from: {}".format(parser, ", ".join(PARSERS)))

        self._state = ConversationState()

        self._action_client = action_client

        self._parser = cfgparser.CFGParser.fromstring(grammar)
        self._grammar = grammar
        self._command_target = command_target

        self.give_examples = give_examples

        self._latest_feedback = None

        self._llm_fallback_to_ner = llm_fallback_to_ner
        self._llm_planner = None
        if parser == PARSER_LLM:
            self._llm_planner = llm_planner or self._create_llm_planner()
        # With the llm parser: the command being handled, and what was asked and answered about it since
        self._command = None
        self._follow_ups = []
        self._question = None
        self._reset_replanning()
        #: With the llm parser: the commands handled before, oldest first (action_server.llm.RememberedCommand), and
        #: when the last one ended (time.time())
        self._memory = []
        self._memory_time = None
        #: With the llm parser: the anchors (apple-1) of the objects memory and replans tell about
        #: (action_server.llm.Anchors)
        self._anchors = None
        if self._llm_planner is not None:
            from action_server.llm import Anchors  # here: the llm package is only needed with the llm parser
            self._anchors = Anchors()
        self._reset_record()

        rospy.loginfo("Started conversation engine with the {} parser".format(
            PARSER_LLM if self._llm_planner else PARSER_NER))

    def _create_llm_planner(self):
        """
        :return: the planner of action_server.llm, its model configured in the bringup's llm_client.yaml; None, so the
            NER model is used, when it cannot be made and llm_fallback_to_ner is set
        """
        try:
            # Imported here, so the engine also works with an action_server that has no llm package
            from action_server.llm import LLMPlanner
            return LLMPlanner.from_config()
        except Exception as e:
            if not self._llm_fallback_to_ner:
                raise
            rospy.logerr("The llm parser cannot be used, using the ner parser instead. {}: {}".format(
                type(e).__name__, e))
            return None

    def user_to_robot_text(self, text):
        """
        Accept raw text from the user.

        :param text: what the user typed or said
        :type text str"""
        self._handle_user_to_robot(text)

    def _handle_user_to_robot(self, text):
        """
        Start processing text from the user. This handles sanitation of the strings and
        any special commands that affect the conversation flow rather than the action (like aborting etc)

        :param text: what the user typed or said
        :type text str
        """
        rospy.loginfo("_handle_user_to_robot('{}')".format(text))

        text = sanitize_text(text)

        if self._handle_special_commands(text):
            return

        if self._state.state == ConversationState.IDLE:
            # parse command and send_goal
            self._handle_command(text)
        elif self._state.state == ConversationState.WAIT_FOR_USER:
            # Update semantics and send updated goal
            self._handle_additional_info(text)
        elif self._state.state == ConversationState.WAIT_FOR_ROBOT:
            # User must wait for robot/action server to reply, cannot handle user input now
            self._handle_user_while_waiting_for_robot(text)
        elif self._state.state == ConversationState.ABORTING:
            self._handle_user_while_aborting(text)

    def _handle_special_commands(self, text):
        """
        Check for special commands that should not be parsed further

        :return: indicating if the text is a special command
        :rtype: bool
        """

        if text.strip() in FORGET_LAST + FORGET_ALL:
            self._forget(everything=text.strip() in FORGET_ALL)
            return True

        stop_words = ["stop", "cancel", "quit", "reset"]
        if any([word for word in stop_words if word in text]):
            rospy.loginfo("_handle_special_commands('{}'):".format(text))
            if self._state.state == ConversationState.IDLE:
                self._say_to_user(random.choice(["I'm not busy",
                                                 "I'm not doing anything"]))
                self._say_ready_for_command()
            elif self._state.state == ConversationState.WAIT_FOR_ROBOT:
                self._stop()
            elif self._state.state == ConversationState.WAIT_FOR_USER:
                self._say_to_user(random.choice(["I'm waiting for you, there's nothing to stop",
                                                 "I can't stop, you stop!"]))

                self._start_new_conversation()
            elif self._state.state == ConversationState.ABORTING:
                self._say_to_user(random.choice(["I'm already stopping, gimme some time!"]))
            return True

        kill_words = ["sudo kill"]
        if any([word for word in kill_words if word in text]):
            rospy.loginfo("_handle_special_commands('{}'): kill action server".format(text))

            self._action_client.cancel_all_async()

            self._say_to_user(random.choice(["Woah, sorry dude for not stopping fast enough!"]))
            os.system("rosnode kill /state_machine")
            self._say_to_user(random.choice(["Killed the action_server, pray for resurrection"]))

            # This is assuming the state machine is back online when a command is received
            self._start_new_conversation()

            return True

    def _stop(self):
        rospy.loginfo("_stop(): Cancelling goals, resetting state")

        def notify_user(event):
            self._say_to_user(
                random.choice(["State machine takes a long time to abort, you can kill it with 'sudo kill'"]))

        self._state.aborting(rospy.Duration(20), notify_user)
        self._action_client.cancel_all_async()
        self._latest_feedback = None

        self._say_to_user(random.choice(["Stop! Hammer time",
                                         "Oops, sorry",
                                         "OK, I'll stop"]))

    def _reset_replanning(self):
        """Forget the tasks of the previous command: what ran, the plan sent last and the replan counts"""
        #: The tasks of this command that ran and failed (action_server.llm.ExecutedTask), oldest first
        self._executed = []
        #: The plan of the task that runs now (action_server.llm.Plan), None with the NER parser
        self._running_plan = None
        self._replans = 0
        self._replans_without_progress = 0
        #: (action, reason) of the step that failed last, to see a plan fail the same way again
        self._last_failure = None
        #: How many times in a row the step of _last_failure failed that way
        self._same_failures = 0

    def _reset_record(self):
        """Start the record of a command for memory: what it was, its last plan's steps, its last task, its last reply"""
        self._record_command = None
        #: The steps of the last plan sent (Plan.answer["steps"]); [] while the model gave none, None when the NER
        #: parser handled the command
        self._record_steps = []
        self._record_outcome = None
        self._record_reply = None

    def _remember(self):
        """
        Keep the command that ends now in memory (with the llm parser): the last MEMORY_SIZE commands.

        Example: "bring me an apple" whose find failed -> RememberedCommand(command="bring me an apple", steps=[find,
        hand-over], outcomes=[find not_found], held=[], result="failed (not_found)").
        """
        if self._llm_planner is None or self._record_command is None:
            return
        from action_server.llm import RememberedCommand  # here: the llm package is only needed with the llm parser
        outcome, reply = self._record_outcome, self._record_reply
        if outcome is None:
            result = 'not done: "{}"'.format(reply) if reply else "not done"
        else:
            failed = next((o for o in outcome.outcomes if not o.succeeded), None)
            result = "succeeded" if outcome.succeeded else "failed ({})".format(
                failed.reason if failed is not None and failed.reason else "unknown")
            if reply:
                result += '; then: "{}"'.format(reply)
        outcomes, held = self._anchors.for_model(outcome.outcomes, outcome.held) if outcome is not None else ([], None)
        self._memory = (self._memory + [RememberedCommand(
            self._record_command, list(self._follow_ups), self._record_steps, outcomes, held, result)])[-MEMORY_SIZE:]
        self._memory_time = time.time()
        self._keep_anchors_of_memory()
        rospy.loginfo("Memory: '{}' {} ({} remembered)".format(self._record_command, result, len(self._memory)))

    def _forget(self, everything):
        """Forget the last remembered command, or all of them, and tell the user"""
        if not self._memory:
            self._say_to_user("I do not remember any command.")
        elif everything:
            self._memory = []
            self._say_to_user("I forgot everything.")
        else:
            forgotten = self._memory.pop()
            self._say_to_user("I forgot: {}.".format(forgotten.command))
        self._keep_anchors_of_memory()
        rospy.loginfo("Memory: forgot {} ({} remembered)".format("everything" if everything else "the last command",
                                                                  len(self._memory)))
        if self._state.state == ConversationState.IDLE:
            # The forgetting was the user's turn: an engine that listens for commands (GPSR) listens again
            self._start_wait_for_command(self._grammar, self._command_target)

    def _forget_after_a_pause(self):
        """A command long after the last one (MEMORY_TIMEOUT) does not continue the earlier ones"""
        if self._memory and time.time() - self._memory_time > MEMORY_TIMEOUT:
            rospy.loginfo("Memory: forgot {} commands after a pause of more than {} s".format(
                len(self._memory), MEMORY_TIMEOUT))
            self._memory = []
            self._keep_anchors_of_memory()

    def _keep_anchors_of_memory(self):
        """
        Keep the anchors memory still mentions, forget the others (34m); with an empty memory the numbers start again.
        Example: the last command that mentioned apple-1 leaves memory -> apple-1 is forgotten.
        """
        if self._anchors is None:
            return
        if not self._memory:
            self._anchors.clear()
            return
        mentioned = set()
        for remembered in self._memory:
            for outcome in remembered.outcomes:
                mentioned.update(e.id for e in outcome.entities)
                mentioned.update(a for f in outcome.effects for a in f.arguments)
            mentioned.update(h.entity.id for h in remembered.held or [])
            mentioned.update(s.get("object") for s in remembered.steps or [])
        self._anchors.keep(mentioned)

    def _start_new_conversation(self):
        self._remember()
        self._reset_record()
        self._state = ConversationState()
        self._latest_feedback = None
        self._command = None
        self._follow_ups = []
        self._question = None
        self._reset_replanning()
        self._say_ready_for_command()  # This is assuming the state machine is back online when a command is received
        self._start_wait_for_command(self._grammar, self._command_target)

    def _handle_command(self, text):
        """
        Parse text into goal semantics, send to action_server
        """
        rospy.loginfo("_handle_command('{}')".format(text))
        self._forget_after_a_pause()
        self._reset_record()
        self._record_command = text

        if self._llm_planner is not None:
            self._command = text
            self._follow_ups = []
            self._reset_replanning()
            self._plan_with_llm()
        else:
            self._handle_command_with_ner(text)

    def _plan_with_llm(self):
        """
        Let the language model plan the command, with the answers the user gave so far, and act on its plan:
        send the task, ask the user what is unclear, or tell the user why it cannot be done.
        """
        try:
            plan = self._llm_planner.plan(self._command, self._follow_ups, self._executed, self._memory,
                                          self._anchors)
        except Exception as e:
            # Whatever goes wrong with the language model, the robot has to stay in the conversation
            rospy.logerr("LLM planning of '{}' failed. {}: {}".format(self._command, type(e).__name__, e))
            # The NER model only takes a fresh command: not an answer, and not what is left after a failed task
            command, is_first_turn = self._command, not self._follow_ups and not self._executed
            self._command = None
            if is_first_turn and self._llm_fallback_to_ner:
                rospy.logwarn("Parsing '{}' with the NER model instead".format(command))
                self._handle_command_with_ner(command)
            else:
                self._record_reply = "Sorry, I could not work that out. Please give me the command again."
                self._say_to_user(self._record_reply)
                self._start_new_conversation()
            return

        if self._executed and plan.assessment:
            rospy.loginfo("Assessment: {}".format(plan.assessment))

        if plan.ok:
            # The reply tells what the robot is going to do, and what it replaced ("a coke instead of a pepsi")
            if plan.reply:
                self._say_to_user(plan.reply)
            self._state.initialize_semantics(plan.recipe)
            self._running_plan = plan
            self._record_steps = plan.answer.get("steps", [])
            self._action_client.send_async_task(str(self._state.current_semantics),
                                                done_cb=self._done_cb,
                                                feedback_cb=self._feedback_cb)
            rospy.loginfo("Task sent: {}".format(self._state.current_semantics))

            self._state.wait_for_robot()
        elif plan.status == "needs_clarification":
            if len(self._follow_ups) >= MAX_FOLLOW_UPS:
                self._record_reply = "Sorry, I still do not understand what you want. Please give me the command again."
                self._say_to_user(self._record_reply)
                self._start_new_conversation()
                return

            # The reply is the question to ask. The user can answer in any words, so the whole grammar applies.
            self._question = plan.reply
            self._state.wait_for_user(target=self._command_target, missing_field=None)
            self._on_request_missing_information(plan.reply, self._grammar, self._command_target)
        else:
            # Not something the robot can do; the reply says why
            self._record_reply = plan.reply
            self._say_to_user(plan.reply)
            self._start_new_conversation()

    def _handle_command_with_ner(self, text):
        """
        Parse text into goal semantics with the NER model, send to action_server
        """
        self._record_steps = None  # no plan of the model: memory keeps the outcomes per action
        try:
            ner_parser = NERParser.fromstring("")
            semantics = ner_parser.parse(self._command_target, text)
            self._state.initialize_semantics(semantics)
            self._action_client.send_async_task(str(self._state.current_semantics),
                                                done_cb=self._done_cb,
                                                feedback_cb=self._feedback_cb)
            rospy.loginfo("Task sent: {}".format(self._state.current_semantics))

            self._state.wait_for_robot()
        except Exception as e:
            rospy.logerr("NER parsing '{}' failed: {}".format(text, e))
            self._log_invalid_command(text)

            if 'sandwich' in text:
                result_sentence = "Try 'sudo {}'.".format(text)
            else:
                result_sentence = random.choice(["You're not making sense.",
                                                 "Don't give me this shit.",
                                                 "Tell me something useful.",
                                                 "This is useless input. Thanks, but no thanks.",
                                                 "Make sense to me, fool!",
                                                 "Talk to the gripper, the PC is too good for you.",
                                                 "Something went terribly wrong.",
                                                 "Would your mother in law understand?",
                                                 "Try 'sudo {}'.".format(text)])
            self._say_to_user(result_sentence)
            self._start_new_conversation()

    def _handle_additional_info(self, text):
        """
        Parse text into additional info according to grammar & target received from action_server result
        """
        rospy.loginfo("_handle_additional_info('{}')".format(text))

        if self._command is not None:
            # The language model plans the whole command again, now with this answer
            self._follow_ups.append((self._question, text))
            self._plan_with_llm()
            return

        words = text.strip().split(" ")
        try:
            additional_semantics = self._parser.parse_raw(self._state.target, words, debug=True)
        except (cfgparser.GrammarError, cfgparser.ParseError) as e:
            rospy.logerr("Parsing '{}' failed: {}".format(text, e))
            sentence = random.choice(["Give me something useful"])
            if self.give_examples:
                example = self._parser.get_random_sentence(self._state.target)
                sentence += ", like '{}'".format(example)
            self._say_to_user(sentence)
            self._state.wait_for_user(missing_field=self._state.missing_field, target=self._state.target)
            return

        rospy.loginfo("additional_semantics: {}".format(additional_semantics))
        sem_str = json.dumps(additional_semantics)
        sem_dict = yaml.safe_load(sem_str)
        rospy.logdebug("parsed: {}".format(sem_dict))

        try:
            rospy.loginfo("Additional_semantics: {}".format(additional_semantics))
            self._state.update_semantics(sem_dict, self._state.missing_field)
            self._say_to_user(random.choice(["OK, that helps!",
                                             "Allright, thanks!"]))

            self._action_client.send_async_task(str(self._state.current_semantics),
                                                done_cb=self._done_cb,
                                                feedback_cb=self._feedback_cb)
            rospy.loginfo("Updated task sent: {}".format(self._state.current_semantics))

            self._state.wait_for_robot()
        except (KeyError, IndexError) as e:
            rospy.logerr("Could not update semantics: {}".format(e))
            self._say_to_user(
                random.choice(["Something went terribly wrong, can we try a new command?",
                               "I didn't understand that, what do you want me to do?",
                               "What would you like me to do? Could you please rephrase you command?"]))
            self._stop()

    def _handle_user_while_waiting_for_robot(self, text):
        """
        Talk with the user while the robot is busy doing stuff
        """
        sentence = random.choice(["I'm busy, give me a sec.",
                                  "Hold on, "])

        if self._latest_feedback:
            sentence += " " + describe_current_subtask(self._latest_feedback.current_subtask)

        self._say_to_user(sentence)

    def _handle_user_while_aborting(self, text):
        """
        Talk with the user while the robot is busy aborting the action
        """
        sentence = random.choice(["Yes, I'll stop ",
                                  "I'm quitting "])

        if self._latest_feedback:
            sentence += describe_current_subtask(self._latest_feedback.current_subtask, prefix=False)

        self._say_to_user(sentence)

    def _say_ready_for_command(self):
        sentence = random.choice(["I'm ready for a command.",
                                  "Your wish is my command.",
                                  "Do you have an assignment for me?",
                                  "Do you have a command for me?",
                                  "Please tell me what to do.",
                                  "Anything to do boss?"])

        if self.give_examples:
            example = self._parser.get_random_sentence(self._command_target)

            sentence += " An example command is: '{}'. ".format(example)

        self._say_to_user(sentence)

    def _done_cb(self, task_outcome):
        """
        The action_server's action is done, which can mean the action is finished (successfully or failed) or
        needs additional info. This last option is handled by _on_request_missing_information and
        the other cases by a starting a new conversation
        """
        rospy.loginfo("_done_cb: Task done -> {to}".format(to=task_outcome))
        assert isinstance(task_outcome, TaskOutcome)
        if task_outcome.result != TaskOutcome.RESULT_MISSING_INFORMATION:
            self._record_outcome = task_outcome  # a question of the action server is not a task that ran
            if self._anchors is not None:
                # What the task found and handled, and where it is now (anchors, 34o)
                self._anchors.update(self._record_steps, task_outcome.outcomes, task_outcome.held)

        self._latest_feedback = None

        if task_outcome.succeeded:
            rospy.loginfo("Action succeeded")
            self._on_task_successful(task_outcome.report)

            self._start_new_conversation()
        elif task_outcome.result == TaskOutcome.RESULT_MISSING_INFORMATION:
            rospy.loginfo("Action needs more info from user")

            sentence = "".join(task_outcome.messages)
            if self._command is not None and len(self._follow_ups) >= MAX_FOLLOW_UPS:
                self._record_reply = "Sorry, I still do not know enough to do that. Please give me the command again."
                self._say_to_user(self._record_reply)
                self._start_new_conversation()
                return

            # With the llm parser, the answer to this question goes to the language model with the command
            self._question = sentence
            target = self._get_grammar_target(task_outcome.missing_field)
            self._state.wait_for_user(target=target,
                                      missing_field=task_outcome.missing_field)
            self._on_request_missing_information(sentence, self._grammar, target)

        elif task_outcome.result in (TaskOutcome.RESULT_TASK_EXECUTION_FAILED,
                                     TaskOutcome.RESULT_TASK_CONFIGURATION_FAILED):
            rospy.loginfo("Action execution failed")
            if self._replan(task_outcome):
                return

            # What was done, what failed and why, and what HERO holds (built from the outcomes of the steps)
            self._on_task_outcome_failed(task_outcome.report)

            self._start_new_conversation()

        elif task_outcome.result == TaskOutcome.RESULT_UNKNOWN:
            rospy.loginfo("Action result: unknown")
            self._on_task_outcome_unknown(task_outcome.report)

            self._start_new_conversation()

        else:
            rospy.loginfo("Action result: other")
            self._say_to_user("".join(task_outcome.messages))

            self._start_new_conversation()

    def _replan(self, task_outcome):
        """
        After a task of the language model's plan failed: tell the user what happened, and let the model plan what is
        left of the command with what happened (action_server.llm.describe_history), within the replan budget.

        Example: "bring me an apple from the dinner table", the grasp fails -> HERO says "I found a apple. I tried to
        pick it up, but my gripper is empty. I am not holding anything.", the model plans another try, HERO says its
        reply and sends the new task.

        :param task_outcome: TaskOutcome of the failed task
        :return: True when the command goes on with a new plan (or a question), False when it ends here
        """
        if self._running_plan is None or self._command is None:
            return False  # the NER parser, or no command of the language model
        failed = next((o for o in task_outcome.outcomes if not o.succeeded), None)
        if failed is None or failed.reason not in REPLAN_REASONS:
            return False
        from action_server.llm import ExecutedTask  # here: the llm package is only needed with the llm parser
        outcomes, held = self._anchors.for_model(task_outcome.outcomes, task_outcome.held)  # anchors, not world ids
        self._executed.append(ExecutedTask(self._running_plan.answer.get("steps", []), outcomes, held))
        self._running_plan = None

        progress = any(o.succeeded for o in task_outcome.outcomes)
        if progress:
            self._replans_without_progress = 0
        failure = (failed.action, failed.reason)
        self._same_failures = self._same_failures + 1 if failure == self._last_failure and not progress else 1
        self._last_failure = failure
        repeated = self._same_failures >= MAX_SAME_FAILURES
        if repeated or self._replans >= MAX_REPLANS_PER_COMMAND or \
                self._replans_without_progress >= MAX_REPLANS_WITHOUT_PROGRESS:
            rospy.loginfo("No replan of '{}': {} {} {}".format(
                self._command, failed.action, failed.reason,
                "{} times in a row".format(self._same_failures) if repeated else
                "after {} replans".format(self._replans)))
            return False

        self._replans += 1
        self._replans_without_progress += 1
        rospy.loginfo("Replan {}/{} of '{}': {} {}".format(
            self._replans, MAX_REPLANS_PER_COMMAND, self._command, failed.action, failed.reason))
        self._say_to_user(task_outcome.report)
        self._plan_with_llm()
        return True

    def _feedback_cb(self, feedback):
        self._latest_feedback = feedback

        rospy.loginfo(feedback.current_subtask)

    @staticmethod
    def _get_grammar_target(missing_field_path):
        """
        Determine which grammar target to use when a particular field of info is missing.
        """
        deepest_field_name = missing_field_path.split('.')[-1]

        grammar_target = "T"

        if 'location' in deepest_field_name:
            grammar_target = 'ROOM_OR_LOCATION'
        elif 'entity' in deepest_field_name:
            grammar_target = 'ROOM_OR_LOCATION'
        elif 'target' in deepest_field_name:
            grammar_target = 'NAMED_PERSON'
        elif 'sentence' in deepest_field_name:
            grammar_target = 'SAY_SENTENCE'
        elif 'object' in deepest_field_name:
            grammar_target = 'NAMED_OBJECT'

        rospy.loginfo("Missing information '{}' must match '{}' in grammar".format(missing_field_path, grammar_target))
        return grammar_target

    @staticmethod
    def _log_invalid_command(text):
        with open("invalid_commands.txt", "a") as dump:
            dump.writelines([text + "\n"])

    def _say_to_user(self, message):
        raise NotImplementedError(
            "How to say something to the user must be implemented in the subclass. "
            "Signature: ```_say_to_user(message: str)```")

    def _on_task_successful(self, message):
        self._say_to_user(message)

    def _on_request_missing_information(self, description, grammar, target):
        rospy.loginfo("_request_missing_information('{}', '{}...', '{}')".format(description, grammar[:10], target))

        # The language model takes any answer, so an example from the grammar would only narrow what the user says
        if self.give_examples and self._command is None:
            example = self._parser.get_random_sentence(self._state.target)
            description += " For example: '{}'".format(example)
        self._say_to_user(description)

    def _on_task_outcome_failed(self, message):
        self._say_to_user(message)

    def _on_task_outcome_unknown(self, message):
        self._say_to_user(message)

    def _start_wait_for_command(self, grammar, target):
        pass

    def is_text_valid_input(self, text):
        """
        Checks if the provided text input is valid by parsing it

        :param text: input text
        :type text: str
        :return: whether the parsing succeeded or failed
        :rtype: bool
        """
        return True


class ConversationEngineUsingTopic(ConversationEngine):
    def __init__(self, robot_name, grammar, command_target, parser=DEFAULT_PARSER, llm_fallback_to_ner=True):

        client = Client(robot_name)

        super(ConversationEngineUsingTopic, self).__init__(client, grammar, command_target, parser=parser,
                                                           llm_fallback_to_ner=llm_fallback_to_ner)

        self._user_to_robot_sub = rospy.Subscriber("user_to_robot", String, self.user_to_robot_msg)
        self._robot_to_user_pub = rospy.Publisher("robot_to_user", String, queue_size=10)

    def user_to_robot_msg(self, msg):
        self._handle_user_to_robot(msg.data)

    def _say_to_user(self, message):
        self._robot_to_user_pub.publish(message)
