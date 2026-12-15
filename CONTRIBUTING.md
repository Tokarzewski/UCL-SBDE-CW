# Contributing to UCL-SBDE-CW

This repository is an archive of the coursework and dissertation from the Smart Buildings and
Digital Engineering MSc at UCL. The module list is in [README.md](README.md).

## Layout and naming

- Each module has its own top-level folder named `<module code> - <module title>`, for example
  `BENV0089 - Dissertation`. Put new files in the folder of the module they belong to.
- Keep file names as they were submitted, so they match the coursework they belong to.

## Branches and commit messages

- The default branch is `master`. For anything beyond adding or updating a coursework file, work
  on a branch (`<type>/<description>`, for example `docs/contributing-close-out`) and open a pull
  request.
- Commit subject: a short imperative sentence that says what changed and in which module, for
  example `Update CW section_3.2.gh`.
- Write prose in UK English.

## Things never to commit

Secrets, personal data of other people (survey responses, names from case studies) and large
simulation output that can be regenerated; keep the inputs and the final results instead.

## Closing a session

Before you end a session that changed this repository, whether you are a person or an agent:

1. List every rule, decision or convention the owner gave during the session that is not yet
   written down in this file or in the README. Examples: naming, paths, release steps, tools to
   avoid.
2. Write each one down in the same change, or open an issue if it needs discussion. A rule that
   exists only in the chat is lost at the next context limit.
3. If work is left half done, put a short dated hand-over note in the pull request description:
   what landed, what ran and what did not, what is still open, and ONE next action.
4. In your final report, say which rules you recorded and where, and which you did not.
