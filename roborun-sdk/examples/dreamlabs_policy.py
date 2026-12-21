"""Run a DreamLabs policy (Dream-1) on your arms through Roborun, from Python — using the same Robot client so you can
switch between DreamLabs and Roborun's hosted API by changing one argument.

    pip install 'roborun-sdk[dreamlabs]'          # DreamLabs' client (dreamlabs-client) and the face blur
    # set up your DreamLabs credentials as DreamLabs documents them (DREAM_API_KEY, or ~/.dreamlabs/credentials)
    roborun up                                    # two YAM arms, cameras top, left and right
    roborun python dreamlabs_policy.py check      # local check: does the model fit this robot? nothing is sent
    roborun python dreamlabs_policy.py shadow     # asks the model, moves nothing, reports what it would do
    roborun python dreamlabs_policy.py run "fold the towel"

DreamLabs' model chooses the motion; Roborun plays it through its own limits (the per-tick clip, the seam and age checks,
the joint and tool speed limits, your rules file), holds the arms when an answer is late, and Stop (the page, the viewer,
`roborun stop`) ends the run at once. The run is a Roborun task: its record, its recording and a dataset episode are not sent
to DreamLabs; like any other task's, they go to your Roborun history (roborun up --no-data-sync keeps them on this computer).
The request timing is kept in log/policy/<id>/ and never leaves this computer.

What is sent to DreamLabs while a run is active: the prompt, both arms' joint angles, grippers and tool poses (computed from
the joint angles), and recent camera frames (face-blurred), with your DreamLabs key. Nothing is sent by `check`.
"""
import sys

from roborun_sdk.client import Robot

MODEL = 'dreamlabs/dream-1-beta'


def main(argv):
    what = argv[0] if argv else 'check'
    # Bind a Robot handle to DreamLabs (switch back to Roborun's hosted API by using plain Robot()).
    # consent=True agrees, for this run only, to send what the docstring above lists to DreamLabs.
    robot = Robot().with_policy('dreamlabs', model=MODEL, consent=True)
    if what == 'check':
        print(robot.check_policy())
        return 0
    prompt = ' '.join(argv[1:]) or 'fold the towel'
    if what == 'shadow':
        task = robot.run(prompt, mode='preview', seconds=20)
        print(task['summary'])
        return 0
    task = robot.run(prompt, arm='both', seconds=60)
    print(task['id'], task['status'], task.get('stop_reason'), task['message'])
    return 0 if task['status'] in ('done', 'stopped') else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
