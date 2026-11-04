<?php
declare(strict_types=1);

$config = require __DIR__ . '/config.php';

// Compatible with PHP 7.4+ (MAMP default) and PHP 8.
$wantsJson = strpos($_SERVER['HTTP_ACCEPT'] ?? '', 'application/json') !== false;

function respond(bool $ok, string $message, int $code, bool $json): void
{
    http_response_code($code);
    if ($json) {
        header('Content-Type: application/json; charset=utf-8');
        echo json_encode($ok ? ['ok' => true] : ['ok' => false, 'error' => $message], JSON_UNESCAPED_UNICODE);
    } else {
        header('Content-Type: text/html; charset=utf-8');
        $safe = htmlspecialchars($message, ENT_QUOTES, 'UTF-8');
        echo "<!doctype html><html lang=\"en\"><head><meta charset=\"utf-8\"><meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">"
           . "<title>Melfield</title><link rel=\"stylesheet\" href=\"assets/css/style.css\"></head>"
           . "<body><main class=\"section container container-narrow\"><h2>" . ($ok ? 'Thank you' : 'Not sent') . "</h2>"
           . "<p class=\"section-lead\">{$safe}</p><a class=\"btn btn-primary\" href=\"index.html\">Back to the site</a></main></body></html>";
    }
    exit;
}

if (($_SERVER['REQUEST_METHOD'] ?? '') !== 'POST') {
    respond(false, 'Method not allowed.', 405, $wantsJson);
}

// Honeypot: bots fill the hidden "website" field. Pretend success.
if (trim((string)($_POST['website'] ?? '')) !== '') {
    respond(true, 'Thank you! We have your application and will be in touch.', 200, $wantsJson);
}

$field = static function (string $key, int $max): string {
    $value = trim((string)($_POST[$key] ?? ''));
    $value = preg_replace('/[\x00-\x1F\x7F]+/u', ' ', $value) ?? '';
    return mb_substr($value, 0, $max);
};

$data = [
    'name'    => $field('name', 120),
    'farm'    => $field('farm', 160),
    'crop'    => $field('crop', 40),
    'area'    => $field('area', 20),
    'region'  => $field('region', 120),
    'contact' => $field('contact', 160),
];
$consent = ($_POST['consent'] ?? '') === '1';

if ($data['name'] === '' || $data['contact'] === '' || !$consent) {
    respond(false, 'Please fill in your name, a phone or email, and tick the consent box.', 422, $wantsJson);
}

$allowedCrops = ['Maize', 'Sunflower', 'Soybean', 'Sugar beet', 'Other'];
if (!in_array($data['crop'], $allowedCrops, true)) {
    $data['crop'] = 'Other';
}

// Neutralise spreadsheet formula injection in the CSV.
$csvSafe = static fn(string $v): string => preg_match('/^[=+\-@]/', $v) ? "'" . $v : $v;

$row = array_merge([gmdate('c')], array_map($csvSafe, array_values($data)));

$file = $config['leads_file'];
$isNew = !is_file($file);
$fh = @fopen($file, 'ab');
if ($fh === false) {
    error_log('Melfield: cannot open leads file ' . $file);
    respond(false, 'Something went wrong on our side. Please try again later.', 500, $wantsJson);
}
flock($fh, LOCK_EX);
if ($isNew) {
    fputcsv($fh, ['submitted_at_utc', 'name', 'farm', 'crop', 'area_ha', 'region', 'contact'], ',', '"', '');
}
fputcsv($fh, $row, ',', '"', '');
flock($fh, LOCK_UN);
fclose($fh);

if ($config['notify_email'] !== '') {
    $lines = [];
    foreach ($data as $k => $v) {
        $lines[] = ucfirst($k) . ': ' . $v;
    }
    $headers = 'From: ' . $config['from_email'] . "\r\n" . 'Content-Type: text/plain; charset=utf-8';
    @mail($config['notify_email'], 'New Melfield pilot application', implode("\n", $lines), $headers);
}

respond(true, 'Thank you! We have your application and will be in touch.', 200, $wantsJson);
