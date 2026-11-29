import json
import re
from urllib.request import Request, urlopen

ALLOWED_SPEECH = r'[^\u4e00-\u9fff0-9，。！？、：；“”‘’（）,.!?% ]'

def ask(port, text):
    payload = {
        'model': 'candidate-qwen',
        'messages': [
            {'role': 'system', 'content': '你是小车的语音助手。用一句简短中文回答问题。只聊天，无执行能力，不声称完成动作。'},
            {'role': 'user', 'content': text},
        ],
        'max_tokens': 32,
        'temperature': 0.2,
        'cache_prompt': True,
    }
    request = Request(f'http://127.0.0.1:{port}/v1/chat/completions',
                      json.dumps(payload).encode(), {'Content-Type': 'application/json'})
    with urlopen(request, timeout=55) as response:
        result = json.load(response)
    reply = re.sub(ALLOWED_SPEECH, '', result['choices'][0]['message']['content']).strip()[:100]
    if not re.search(r'[\u4e00-\u9fff]', reply):
        raise ValueError('模型回复没有可播报的中文')
    return reply
