"""The web viewer's scene seen straight from above."""
from functools import partial

from . import web_look
from .web_look import Rest, apply  # noqa: F401

dress = partial(web_look.dress, top=True)
