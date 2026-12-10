# Instructions for Agents

This file guides any AI agent working on the **Multi-Modal Morphobot** project (BAU · ECE · Final Year Project).
Follow these instructions in order before you start any task.

---

## 1. Read the project knowledge first

Before you do anything else (answering, planning, writing code, or editing files), read the whole of:

**[`PROJECT_KNOWLEDGE.md`](PROJECT_KNOWLEDGE.md)**

It is the single source of truth for this project. It covers:

- what the robot is, the team, and where we are now (FYP2)
- hardware specs with their sources ([R] report, [D] datasheet, [CAD], [A] assumption)
- the software and autonomy design
- known errors in the FYP1 report
- the current mechanical design and the **rejected approaches** (do not propose them again)
- the simulation files, versions and controls
- SolidWorks status
- the team's working preferences

Rules that come from it:

- Do not re-derive or contradict what it says unless the user asks you to change it.
- Use real component sizes, and mark any new assumption as **[A]**. Never invent specs.
- If you find something in it that is wrong or out of date, tell the user. Do not silently change it.

---

## 2. Keep the progress tracker up to date

The team tracker is a GitHub Pages site:

**https://bacharalzein.github.io/4-loop/tracker/**

It shows a countdown to the deadline (**15/12/2026, 23:59 Beirut time**), an overall progress bar, and one big section per work area, each with its own subtasks. The sections are **AI model, Simulation, Electric components, Design**.

The page reads all its content from **[`tracker/tasks.json`](tracker/tasks.json)**. Never edit `tracker/index.html` to change tasks. Only edit `tasks.json`.

### When to update it

- **At the start of a work session:** set the task you're about to work on to `"doing"`, and put your teammate's name in `owner`.
- **When the task is finished:** set it to `"done"`.
- **When new work comes up:** add a new task to the right section.
- If the user says to, update it at other times too.

Ask the user which teammate they are (Ahmad, Ali, Bashar or Mohammad) if you don't already know.

### Task format

```json
{ "id": "sim-6", "title": "Short, plain description", "status": "todo", "owner": "Ali", "note": "" }
```

- `id`: the section prefix (`ai`, `sim`, `elec`, `design`) plus the next unused number. Never reuse or renumber ids.
- `status`: exactly one of `"todo"`, `"doing"`, `"done"`.
- `owner`: a teammate's first name, or `""`.
- `note`: optional short context (one line).
- `due`: optional due date as `"YYYY-MM-DD"` (Beirut time). The page shows "due tomorrow" or "overdue" next to the task. Leave the field out if there's no due date.
- Every time you edit the file, also set the top-level `"updated"` (YYYY-MM-DD) and `"updated_by"` (teammate name).
- Don't delete tasks that are `done`. Only delete a task if the user asks.
- To add a new big section, add an object to `sections` with a new `id`, a `title` and a `tasks` array. Check with the user first.

### How to publish the change

Everyone pushes straight to `main`, so pull first to avoid overwriting a teammate's update:

```powershell
git pull --rebase origin main
```

1. Make the edit to `tracker/tasks.json`.
2. Check the JSON is valid: `node -e "JSON.parse(require('fs').readFileSync('tracker/tasks.json','utf8'))"`. If it's not valid, the whole page breaks.
3. Commit only that file, with a message like `tracker: sim-4 done (Ali)`.
4. Push with `git push origin main`. If the push is rejected, run `git pull --rebase origin main`, fix any conflict in `tasks.json` by keeping **both** teammates' changes, and push again.
5. The site updates about a minute after the push.

---

<!-- More instructions will be added below. -->
