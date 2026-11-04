<?php
// Melfield site settings. Fill in before going live.
return [
    // Where pilot applications are emailed. Leave empty to only store them in storage/leads.csv.
    'notify_email' => '',
    // Sender address for notification emails (must be allowed by your mail server).
    'from_email'   => 'no-reply@example.com',
    // File where applications are stored (outside public access, see storage/.htaccess).
    'leads_file'   => __DIR__ . '/storage/leads.csv',
];
