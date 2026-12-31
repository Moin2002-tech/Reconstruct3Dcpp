const toggle = document.getElementById('toggle');
const closeBtn = document.getElementById('close');
const sideNav = document.getElementById('sideNav');
toggle.addEventListener('click', () => { sideNav.classList.add('open'); document.body.classList.add('menu-open'); });
closeBtn.addEventListener('click', () => { sideNav.classList.remove('open'); document.body.classList.remove('menu-open'); });