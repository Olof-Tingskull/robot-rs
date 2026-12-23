# The harness: a language model steers

The aim of the whole project is that a language model does the work: it looks, thinks, calls functions and writes new ones, in a world that goes on living. The
harness is what makes that possible, and the page is where a person watches and talks with it.

On the page, open the chat and pick a scene, or the other way round. Write what it is to do, or give it a test as its task and say
what you settle for: then it is told what the test found after every try, and goes on until it is good enough.

Who steers is picked under the chat (`harness/models.toml`): Claude through Claude Code (`claude`), or Gemini through Google's
Antigravity (`agy`). Both run on the subscription you are signed in to; no key is given to them. They have five tools and nothing
else: run a script, write a function, read one, start the world anew, and finish. They cannot reach files or a
terminal, and cannot change a function that was there before. Antigravity reads files without asking, so it is started in a cage
(macOS `sandbox-exec`) where yours cannot be read: elsewhere than on a Mac, Gemini is refused.

They cannot see the film. In a script they can look at all that has happened since the world began, as often as they like: `pictures`
(a sheet: many sides at many times), `track` and `chart` (how something moved, turned and was pressed, as rows and as curves), and
`happened` (what touched, let go, slid and tilted, and when). See `functions/robot.d.ts` and `functions/library/look/see.ts`.

Finish does the whole list from the start in a new world. If that is good enough, and better than the way there was, it is saved in
`functions/recipes/` for that scene. New functions stay in `functions/library/`: a tree of folders, where each folder says in
`about.md` what belongs in it and each file in its first line what it is for. The model is shown the tree and reads how the
functions are called when it needs them; it cannot make a file or a folder without saying what it is for. The types of what is written are checked with
`deno`, if that is installed.

Every conversation is kept in `data/talks/` (`harness/src/checkpoint.rs`) after each thing that is done: what was said, and the
orders the world has been given, from which it is done again exactly. When the page is started again it goes on where it was, and
earlier conversations are listed in the chat, to be taken up again.

## The files

`harness/src/session.rs` is the conversation and its world, `tools.rs` what the model can do, `driver.rs` the models, `checkpoint.rs` what is kept, `make.rs` scenes
made on the page. What the model is told at the start is `words.md`, with `words_hand.md` or `words_arm.md`.
