# meteor

SprMeteor, the node for the perception network. **No model is fitted.** The slot (`model_name`, `model_sha256`) is empty:
the node watches the camera views, reports `NO_MODEL`, and publishes no SPR frame. With a name in the slot it reports
`NO_RUNTIME` and still publishes none. What a model must deliver: [README](../README.md).
