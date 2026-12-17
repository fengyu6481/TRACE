"""DeepSeek image interpretation for parked color-block search."""
import base64
import json
from pathlib import Path
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen

from red_search_vision import CLEAR_NO_TARGET, UNOBSERVABLE, VISIBLE_TARGET

MODEL = 'deepseek-flash'
ENDPOINT = 'https://api.deepseek.com/chat/completions'
TARGETS = {
    'red': 'red',
    'blue': 'blue',
    'green': 'green',
}

PROMPT = """Analyze three successive RGB frames from a stationary lab robot.
First identify the designated stand: the small narrow white pedestal standing
directly on the floor in the current camera's foreground. It may be off-center.
Ignore all other stands, tables, shelving, people, and background objects.
Inspect the top surface of that specific pedestal in a single evidence frame.

Set target_found and on_foreground_stand_top to true only if the same frame
clearly shows a small {color} block physically resting on the designated pedestal's
top surface. A {color} item on a distant stand or desk, on the floor, or behind or
beside the pedestal does not count, even if it visually overlaps the pedestal.
If the designated top is clearly visible and there is no {color} block on it,
set both fields to false. If the top is out of frame or the contact is unclear,
use null for the uncertain fields. Never infer placement from proximity alone.

Set stand_visible to true if the designated pedestal can be identified, even
when its top cannot be inspected. A large cardboard panel covering the
foreground pedestal or its top is a confirmed occlusion: set cardboard_occlusion
to true, target_found and on_foreground_stand_top to false, and select the frame
that shows the blocker. Do not require the pedestal itself to remain visible.
Set cardboard_occlusion to false only when the designated top is unobstructed.
If neither the stand nor a blocker can be identified, use null for uncertain
fields. Do not infer cardboard from the absence of the stand.

Return only one JSON object. Fields: stand_visible, target_found,
on_foreground_stand_top, and cardboard_occlusion (true, false, or null);
evidence_frame (1, 2, or 3, or null if there is no usable evidence).
"""


def assess_station(rows, api_key, target='red'):
    """Interpret one batch and retain the validated response and its RGB evidence."""
    if len(rows) != 3:
        return dict(state=UNOBSERVABLE, reason='insufficient_fresh_rgbd')

    try:
        content = [{'type': 'text', 'text': PROMPT.format(color=TARGETS[target])}]
        for row in rows:
            data = base64.b64encode(Path(row['image']).read_bytes()).decode('ascii')
            content.append({'type': 'image_url',
                            'image_url': {'url': 'data:image/png;base64,' + data}})
        request = Request(
            ENDPOINT,
            data=json.dumps({
                'model': MODEL, 'thinking': {'type': 'disabled'},
                'response_format': {'type': 'json_object'}, 'max_tokens': 256,
                'messages': [{'role': 'user', 'content': content}],
            }).encode('utf-8'),
            headers={'Authorization': 'Bearer ' + api_key, 'Content-Type': 'application/json'},
        )
        with urlopen(request, timeout=15) as response:
            message = json.load(response)['choices'][0]['message']['content']
        answer = json.loads(message)
        return classify(answer, rows, target)
    except HTTPError as error:
        return dict(state=UNOBSERVABLE, reason='deepseek_http_error', http_status=error.code)
    except URLError:
        return dict(state=UNOBSERVABLE, reason='deepseek_connection_error')
    except (TimeoutError, OSError):
        return dict(state=UNOBSERVABLE, reason='deepseek_request_or_image_error')
    except (KeyError, IndexError, TypeError, ValueError):
        return dict(state=UNOBSERVABLE, reason='deepseek_invalid_response')


def classify(answer, rows, target_id='red'):
    if not isinstance(answer, dict):
        raise ValueError('expected JSON object')
    keys = ('stand_visible', 'target_found', 'cardboard_occlusion', 'on_foreground_stand_top')
    stand, target, cardboard, on_top = (answer[key] for key in keys)
    if any(value is not None and type(value) is not bool for value in (stand, target, cardboard, on_top)):
        raise ValueError('invalid observation flags')
    frame = answer['evidence_frame']
    if frame is not None and (type(frame) is not int or not 1 <= frame <= len(rows)):
        raise ValueError('invalid evidence frame')
    result = dict(state=UNOBSERVABLE, reason='deepseek_uncertain', model=MODEL,
                  model_observation={**dict(zip(keys, (stand, target, cardboard, on_top))), 'evidence_frame': frame})
    # A confirmed cardboard occluder is itself usable evidence even when the
    # model omitted an evidence-frame index. Keep the observation actionable
    # and attach the first frame so the event remains auditable.
    if cardboard is True and frame is None:
        frame = 1
        result['model_observation']['evidence_frame'] = frame
    if frame is None:
        return result
    row = rows[frame - 1]
    result.update(image=row['image'], stamp=row['stamp'])
    if stand is True and target is True and on_top is True and cardboard is not True:
        result.update(state=VISIBLE_TARGET, reason=f'{target_id}_block_on_visible_support')
    elif stand is True and target is False and on_top is False and cardboard is not True:
        result.update(state=CLEAR_NO_TARGET, reason=f'no_confirmed_{target_id}_block_on_visible_support')
    elif cardboard is True and target is not True and on_top is not True:
        result.update(reason='white_support_fully_hidden')
    return result

