# Security policy

## Reporting a vulnerability

Please report suspected security vulnerabilities privately so maintainers can investigate and prepare a fix before technical details become public.

Use GitHub’s [Report a vulnerability form](https://github.com/adswill/OnAir-SDR/security/advisories/new). If the form is unavailable, open a public issue titled **Request for private security contact** and ask a maintainer how to reach them privately. Keep the issue free of technical details, affected components, logs, and attachments.

## What to include

A report based on code review is welcome. You can submit one even if you have not reproduced the issue on a running system.

- Identify the affected component and release, tag, or commit. Include the operating system, board, or deployment configuration if relevant.
- Describe the expected behavior, what you observed or inferred, and the security consequence. Explain who could be affected and what access or configuration the issue requires.
- Include relevant source links, a minimal test using synthetic data, or redacted logs. Clearly identify what you verified and what still needs confirmation.

Remove passwords, tokens, signing material, private recordings, and identifying information before sharing evidence. If verification would require transmitting RF, interrupting a live relay, or accessing another person’s system or data, submit the evidence you already have.

## Scope and affected versions

Reports are welcome for code, firmware, device images, packaging, release tooling, and services maintained in this repository. For a deployment-specific issue, identify whether it affects the shipped defaults, an optional setting, or a particular hosting environment.

Report the version you reviewed, including an older release if applicable. Maintainers can determine the affected release range during triage.

## Coordinated disclosure

Please use the private report for follow-up and coordinate public disclosure with a maintainer. Maintainers can use a GitHub security advisory to document affected versions, workarounds, and a fixed release, and to request a CVE identifier where appropriate. Let the maintainer know how you would like to be credited or if you prefer to remain anonymous.
