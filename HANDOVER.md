# Handover

For a teammate or friend who already has Claude: the project, and the skills and working rules we use on it.

## Start here

1. Clone this repo and open the folder in Claude Code.
2. Paste:

> Read HANDOVER.md and follow the "For Claude" section. Ask me before you change anything on my computer.

3. Restart Claude so the new skills load.

## For Claude

**Learn the project.** Read [Instruction.md](Instruction.md), then all of [PROJECT_KNOWLEDGE.md](PROJECT_KNOWLEDGE.md), and follow them. Give a short summary of what the project is and where it stands.

**Set up the skills.** Say what you will change and get the user's OK first.

1. Check for Node.js 20 or newer and Git. If one is missing, say so.
2. Add the marketplace `anthropics/claude-plugins-official` if it is not there.
3. Install from it: `superpowers`, `frontend-design`, `playwright`, `claude-md-management`. Skip any already installed.
4. Copy `claude-handover/skills/teardown` into the user's `.claude/skills` folder. If a `teardown` skill is already there, ask before replacing it.
5. In the copied folder run `npm install`, then `npx playwright install chromium`.
6. Show them `claude-handover/CLAUDE.md` and `claude-handover/KNOWLEDGE.md`, and ask which rules they want in their own `CLAUDE.md`. Do not overwrite what they have.
7. Report what was installed and what failed.

## Where things are

| Path | What it is |
|---|---|
| `morphobot-sim-v3.0.html` | The simulator. Open it in a browser. |
| `morphobot-v3.1/` | Simulator source with the realism layer (see PROJECT_KNOWLEDGE.md, section 6) |
| `ai_detection_model/` | AI and autonomy software. Start with its `README.md`. |
| `tracker/` | [Team progress tracker](https://bacharalzein.github.io/4-loop/tracker/). Update it as Instruction.md section 2 says. |
| [claude-handover/SKILLS.md](claude-handover/SKILLS.md) | Each skill and what to say to use it |

The team tracker rules apply to team members only. If you are not on the team, do not edit or push the tracker.
