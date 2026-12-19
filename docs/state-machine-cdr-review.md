Autonomy  

  

State Machine (5)  

 What is astronaut assistance? 

The commands. Waiting for part of mission to be activated 

Is that state itself handling things? Are there separate states for different commands? 

State machine gets large if each command is a state 

You won't use the states outside of the mission 

What happens if stuck state pops? You'd have a lot of different transition lines 

May or may not be good 

Is complexity from the number of states or state transitions? 

State transitions 

Adam says: you could have state machines of state machines. You could have astronaut mission be its own set of states and not connect it to avoid troubles. You can't get kicked out of one state machine into another. Shouldn't cram a lot into a state. Some already do more than they should. 

What is hierarchical decoupling? 

Just the state machinew ithin the state machine 

What is monolithic state growth? 

If we add all into a flat state hierarchy, the connections wouldn't be great. 

Adam challenges this, you shouldn't need to handle every transition in  your switch case, we already don't 

Luke says you have to consider a lot more edge cases 

There's some already existing issues i our codebase with this 

How is the rover driving? How do you handle it driving from point to point in each state? 

Can always go  back to navigating state 

Nav state for getting back from astronaut? 

This is where it gets messy 

Looks like there's a bunch of sister navigating states  

Maybe navigating logic is something that needs to get pulled out and abstracted into a new way. Structurally, maybe it's not a state machine thing. Adam doesn't know solution, bu ta lot of the problem is a lot of the ocmplexity is figuring out where some states need to return to, and context isn't isolated to the state machine. Needs to jump through hoops to figure out where to go 

A lot of what autonomy does it nav from pos to pos, but we have so many different reasons for doing that ithat it would be interesting ot look at to look into navigating being accessible as a behavior that can pass in context 

Teams that use ROS can have actions that have layer underneath that has rover trying to go places, and they submit paths to a topic, and another program recieves paths. They don't have a nav state. They have finding marker, finding tag state, and those are handled in a different layer. Different than how we do it. 

Navigating is not abstracted enough and might need to come out of the state machine. Could simplify state machine in some way. 

Grant asks if rover drive point to point is s ervice. Could move statemachine to a handler. 

Clayton asks do we not already do this? 

Adam says we have the geo path planner, but navigating state in general is responsible for reading out the path planner and figuring out the mundane stuff like recalculating drive logic. A lot of boliler plate logic copied from nav state into toher states that need to drive. Instead of handling logic of translating path into movement, it can be a service that's always doing it because everyohne needs it. 

Clayton agrees with adam. We already do some of it to get path, hand off, set drive powers, and also checks for things like if we're at waypoint. It's what nav state should be, and other states that need to drive robot should be slightly different. They don't use stanley or geoplanner. They use object detectors and geolocating to drive directly to geolocated point. Logic for moving rover is different in different states. Reason it goes back to nav state is because of state transitions 

Adam says "i guess", there's a big bottleneck in the middle that makes the state machine look really complex. 

Grant says if you're doing navigation as a service, you could still implement logic of approaching in specific states. If most of the time you're nav to point a in states, you still have the option to not do that and have specific logic for approach objct, apprioach tag, etc.  

Clayton says abstraction is sort of already there and stanley, all of the stuff that drives the rover is reused by the different states. 

Grant asks if there's any info lost going in and out of nav state 

Luke says not that i know of 

Adam says that info goes into waypoint machine handler 

Waypoint handler is the message board states use to talk to each other 

Most state transition logic stored in the different handlers 

Is there info needed to be tansferred between state sin the new state machine? Like with astronaut? 

The state when it's picking up hammer, whether it's grabbed it, how many times its fialed, state of electromagnet, gripper 

Come needs to know if it's actually grabbed it 

If you enter state, do you always start from top of state? Is there a meaningful top of state? Is there always one piece of logic that's always executing?  

Kind of. If lose visual on marker, it'll boot itself back into search pattern, and it'll do that until it finds the marker. If loses while approaching, waits to go back into search 

If rover stuck while searching? 

No, it nukes it (used to) 

 

Note for future CDRs: put links to mermaid code viewer on slides, big diagrams get hard to read as screenshots 

Clayton asks if people are familiar with how state machine works 

If event happens, say you're in nav and get stuck, when triggered, special bool toggle, and if true, when stuck state, nav gets stored in memory just how it was. Stuck does its thing, then returns to calling state (nav), then resumes nav right where it left off. You can do this for any state 

Search pattern figured out by better pathing 

We need an approaching method 

Clayton says remember we have git 

GPS kind of needed for astronaut portion 

If you ever lost it, you'd be screwed 

Search astronaut state. This is a serious idea. 

GPS is useless for getting super close to astronaut. Hybrid approach with vision based too. 

Auto head will be about a foot off the ground. Seeing 20m away far.  

If suit is red, if astronaut craps itself, look for red. If astronaut is lower, could be harder to see though 

Why don't we have sunglasses for the camera? 

ZEDs have built in polarizers, but they aren't great when the sun is staring directly at it 

Obstacle avoidance during astronaut states? 

Ideally should just work, and astronaut is not an obstacle 

Core board having funcitoning IMU? 

No, we wil have to use the ZED 

How much of a redesign do we want to do? This is the biggest redesign to the state machine in 4-5 years. Do we want to  be able to individually test and invoke things? 

If difficulty of making test set up? Particularly for astronaut, being able to robustly start and test those has a lot of value because it makes it much easier to get the points which makes it must faster to complete. 

The state you're on has no additional context, so yu likely could just do that 

Adam doesn't see how you could individually inject a state. 

Grant says search pattern should be smart enough to create search pattern if there isn't one. He imagines that state is smart enough that it makes the spiral and the state is like yay we have tested the behavior.  

Luke says spiral was easy to modify on its own 

Grant more concerned about nav state if we can't test it individually 

Morgan saying a lot of the states needing context to be invoked individually. If we know what it needs, can we inject a state read in with the params we know we need, can have flag on autonomy that can save params as it transitions between states. 

Luke says it's something we're thinking of already, like for visualizer 

Evenetually we'll get to a state where we can redo past things we've done with visualizer and input replication in the sim 

Grant asks what makes the non idealness necessary for our state machine? 

Adam says it's not we've just stored stuff in giant singletons 

Lot of other state machine implementations pass logic around that's massive and ugly . If want to unit test state, can have context, and context determines how it behaves. Has to make sure put everything correct into the handlers. Some are global things that require a big architecting. That would be a summer despaghettification. 

Elisha says that if you want to test specific state, can have handlers in sim to do it for you and skip everything before that. Sim won't require previous steps so you could go straight to relevant autonomy state and ignore previous ones. It would be nice to load states mid run. 

Could allow us to remove recall state adam says 

Would require architecture that would be difficult to do with everything else 

Velocity Speed Control (1)  

A lot of the stuff is done  

Is this going to be put on drive board? 

It could be helpful for other subteams and not necessarily something that autonomy needs to do 

We're controlling the speed along the path, right? Just going to thrust ourselves forward until we get there 

Do we speed up when trying to go up a hill? 

No, we actually slow down. This should be a separate project though 

Difference between sequence of waypointas and trajectories. Does not necessarily spiral into a bunch of other stuff to say to go on a path along a velocity 