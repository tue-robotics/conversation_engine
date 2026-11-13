# conversation_engine
The conversation_engine package provides a way to conversate with a robot to give it commands

The ConversationEngine processes text and generates text, which together form a conversation. 

The ConversationEngine start idle and then waits for input from the user. 
When text (for example: 'go to the kitchen') is received, it is parsed by the [grammar_parser](https://github.com/tue-robotics/grammar_parser).

The result is a so-called 'semantics dictionary' that describes an action and parametrizes an action. For example, a 'go-to' action is parametrized with the destination (e.g. 'kitchen'). 

That action description is sent (as a [action_server_msgs/Task](https://github.com/tue-robotics/action_server/blob/master/action_server_msgs/action/Task.action)) to the [action_server](https://github.com/tue-robotics/action_server), which then tries to execute the action. 
The ConversationEngine is then waiting for the underlying robot to execute the action. 

There are several ways in which execution can fail (all specified in [action_server_msgs/Task](https://github.com/tue-robotics/action_server/blob/master/action_server_msgs/action/Task.action)). The most interesting for the conversation_engine is failing due to missing information. 
In that case, the action description was under-specified and needs more information. For example, if the command is "Find a person", the action_server misses the information of where to find a person and who to find. 

When this happens, the action_server specifies what field is missing. The ConversationEngine is configured with some mapping that specifies what subtree of the grammar to use for what field of missing information. For example, if the missing field is a location, the grammar target can try to parse the next text as a LOCATION. 

The ConversationEngine then generates a string asking for a location and wait for the user to reply with the missing information. 

When the additional information is received, it is parsed again, now using the e.g. LOCATION as the target for the parsing. If that gives a useable result, the semantics of the current action are updated and extended with the new info and the extended description is again sent to the action_server and the cycle begins again.
When an action is actually starting, the action_server provides some feedback about it's current (sub)task and the ConversationEngine passes that on to the user. 

## Parsers

What turns a command into the semantics dictionary is chosen with the `parser` argument of `ConversationEngine`, which the `engine` node and the GPSR challenge read from their `~parser` parameter:

| `parser` | Command | Answer to a question of the robot |
|---|---|---|
| `ner` (default) | The BERT model of the [ner_model](https://github.com/tue-robotics/ner_model) package, with its entity linker | Parsed with the grammar, as described above |
| `llm` | A language model, `action_server.llm` in the [action_server](https://github.com/tue-robotics/action_server) | Given to the language model together with the command and the question; it plans the whole command again |

With `llm` the robot first says what it is going to do ("I do not have pepsi, so I will bring you a coke instead"). When a command is unclear the language model asks about it itself, and when the robot cannot do something it says why, without bothering the action_server.

`~llm_fallback_to_ner` (default true) makes the engine parse a command with the NER model when the language model cannot be used: no settings, no network, or no usable plan.

```bash
rosrun conversation_engine engine _robot:=hero _challenge:=challenge_gpsr _parser:=llm
rostopic pub -1 /user_to_robot std_msgs/String "could you get me a pepsi"
rostopic echo /robot_to_user
```
